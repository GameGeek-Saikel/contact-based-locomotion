# Positioning

This page states the target architecture and the claim boundary. It describes the system the project is building; a bounded PCMF prototype and the motion scheduler implement part of it, while the borrowed Motion Matching backend remains a comparison baseline, not the design. Status is defined in [Status](Status.md).

## Target architecture

| Layer | Responsibility | Writes |
|---|---|---|
| Physical kernel | Canonical state, authority, contact budget, friction, impulse, energy, collision, height plan, facing | Horizontal position/velocity, contact/force/impulse; height and facing through accounted channels |
| Physics-coupled motion field (PCMF) | Pose, phase proposal, contact plan, anchors, root report | Pose/proposal; never body state |
| Coupling and bridge | Typed contract, tick order, prediction, correction, ledger | Bounded corrections; never a second body writer |

The kernel is the only body-state writer. The PCMF writes pose, foot anchors, a phase proposal, and a contact plan. The coupling layer predicts and corrects; it cannot add energy or teleport the body.

## Claim boundary

The target body is **upright, yaw-only, and quasi-static** for load: no CoM offset in the dynamics, no inertia tensor, no pitch/roll, no falling/recovery, and no contact torque. The physical claim is **horizontal/contact**: X/Y body displacement and support contact are produced by the contact-impulse solve. Vertical height, facing, collision, and display are **accounted channels** with explicit writers, budgets, and failure modes. Ballistic flight, jump, fall, and landing impulse are out of scope. The detailed table is in [Claim boundary](ClaimBoundary.md).

| Channel | Physical? | Accounting |
|---|---|---|
| Horizontal X/Y displacement | Yes: contact impulse | Energy projection, impulse ledger |
| Support/contact | Yes: contact budget | Normal/tangential split |
| Vertical height | No: support-height plan | Lift work `mg Δh` booked; no ballistic flight/jump/fall/landing |
| Facing/yaw | No: yaw controller | `ΔL = τ Δt`; turn/traction cap |
| Collision slide | No: collide-and-slide | Normal impulse; kinematic tangential projection |

"Fully physical" is not used for the whole body state. The kernel is fully physical only for horizontal/contact; the other channels are accounted. A future version may add pitch/roll/falling or contact torque; until then the claim stays horizontal/contact-physical.

## What the project claims

| Claim | Status (see [Status](Status.md)) |
|---|---|
| A deterministic contact-impulse kernel writes horizontal/contact state | Implemented core; motion-contract fields installed |
| Vertical height/facing/collision are accounted channels | Specified; reference accounting path |
| Input does not write body state; it proposes phase and a clipped station-foot interval | Target contract |
| The PCMF is a compact field + one contact solve + force feedback | Specified |
| Field <=20 cycles / 300 key poses / 2 MB | Planning reference |
| 100 characters, 1.5 ms animation CPU | Future planning reference; not a gate |
| One-tick predictor-corrector | Specified; reference latch is fallback |
| End-to-end crowd budget | Future planning reference |
| Upright/yaw-only quasi-static load; no CoM/inertia/falling/contact torque | Target claim boundary |
| Ballistic flight/jump/fall/landing | Out of scope; reference gravity path is debug |

## Contact programs

A movement technique is a **contact program**, not a transition graph:

| Part | Data | Effect |
|---|---|---|
| Locomotion pattern | Contact/non-contact regime, balance, posture/angular freedom, target speed, force/power envelope, traction, contact gate, support policy | Selects the physical regime |
| Turn constraint | `a(v)=A0+A1v+A2v²`, pivot, yaw-rate cap | Turn response |
| Impulse profile | Force cap, charge, hold, target speed, release, budget, phase mask | Push/brake/burst |
| Per-limb force site | Force, direction, wind-up, follow-through, brake, slip limit | Loads one limb; carried to PCMF |
| Medium/surface | Gravity, buoyancy, drag, friction, resistance | Material behavior |
| Contact channel | Phase, anchor, planted point, normal, offset | Two to eight limbs |

The designer states physical intent; the kernel produces the response. The stance is a prescribed-velocity contact boundary, not a free rigid body; the animation influences canonical state only through that boundary and the accounted impulses.

## PCMF

The PCMF replaces clip search plus foot-lock/display-grounding/rebase patches with:

1. a compact pose field plus a **discrete contact-pattern set**;
2. a kernel-predicted, force-limited query and a **contact plan**;
3. one contact-constrained pose solve;
4. per-limb force feedback.

The field is evaluated by continuous weights inside a selected contact pattern. Phase is defined in [Phase model](PhaseModel.md); the contact plan/footholds in [Contact plan](ContactPlan.md); the field asset in [Field asset](FieldAsset.md). The solve, force feedback, data, performance, and validation are in [Motion adaptation](MotionAdaptation.md).

## Morphology and scale

The contract has eight limb channels. The field is not automatically morphology-neutral: a topology/retarget map defines limb roles, joint mapping, foot frame, reach, and scale. Gates (step, slip, skin, slope) use a per-morphology profile scaled by body dimensions, not fixed humanoid numbers. A six-leg stance uses the same contract/solve path; a non-humanoid field is a separate prior.

## The three layers

| Layer | Code | May write | Must not write |
|---|---|---|---|
| Kernel | `Cbl/` | Horizontal/contact state; accounted height/facing/collision | Pose, phase |
| PCMF | `Cbl/Animation/Pcmf/` prototype; reference backend in `Demo/Reference/Animation`/`Demo/Animation` | Pose, phase proposal, plan, anchors, report | Body state |
| Coupling | `Demo/Reference/Bridge/`, `Cbl/Coupling` | Schedule, prediction, bounded corrections | Body state, pose itself |

The target module path and the borrowed reference backend are separate. The contract types live in the kernel install tree because they are part of the stable C ABI; the PCMF backend is C++ behind the contract.

## Tick order

There is one normative sequence: apply the plan committed at the previous tick, predict the current report, validate it (phase window, anchor/foothold, contact state, confidence, impulse cap), step the kernel, build motion query, evaluate PCMF, correct against the actual report, then branch on `TickKind`: on a `ReplanTick` draft, validate, and commit the next plan; on a `LeaseTick` carry or extend the lease without a draft or commit. The reference latch is a fallback only. See [Frame pipeline](FramePipeline.md) and [Latency](Latency.md).

## Performance

The kernel budget is 0.07-0.15 ms/character for common humanoid motion, which is 7-15 ms for 100 characters before animation. The measured reference is 6.9-7.6 µs per character on the flat scene and 31-38 µs on the course scene; it is an order-of-magnitude range from one host, not a gate. The PCMF field/solve planning reference is 1.5 ms, plus a planner line; the end-to-end crowd reference must also include coupling, probes, collision, pose apply, and kernel LOD or spatial partition. No 1.5 ms total claim is made. See [Performance budget](../Reference/PerformanceBudget.md).

## How to falsify

| Claim | Falsification |
|---|---|
| Horizontal/contact is physical | Remove support; no propulsion. Replace the PCMF backend; horizontal kernel output unchanged for the same contact input. |
| Height/facing/collision are accounted | Book lift work/yaw momentum/slide; inspect no unaccounted write beyond the declared writer/budget. |
| One writer | No host path writes horizontal state; height/facing/collision writes are in the accounted table; the display root is canonical proxy plus a bounded display-only residual. |
| Contact pattern is discrete | No fractional support reaches the force gate; pattern changes are events with hysteresis. |
| Contact model | Three or more contacts or heterogeneous normals use the equilibrium QP; non-convergence fails closed; yaw is accounted, not contact torque. |
| Contact plan | Every stance tick has a committed plan/confirmation; tick N uses the plan committed at N-1; refresh does not release anchors; plan failure falls back without invented support. |
| Predictor | Contact-input age 0 only in steady support; plan-confirmed speculative contacts use a bounded ramp; unpredicted transitions record hole rate, impulse, and duration; impulse cap/debt observable. |
| Energy | Positive work is budgeted; braking removes energy under separate brake authority and a capped regenerative sink; a brake-only tick does not raise body energy. |
| PCMF data/performance/terrain | Data gate, crowd p95/p99, force causality, terrain matrix, independent validation. |

## Related documents

- [Claim boundary](ClaimBoundary.md): physical vs accounted.
- [Phase model](PhaseModel.md), [Contact plan](ContactPlan.md), [Motion contract](Contract.md), [Field asset](FieldAsset.md).
- [Status](Status.md): canonical status matrix.
- [Kernel](Kernel.md), [Animation](Animation.md), [Motion adaptation](MotionAdaptation.md), [Coupling](Coupling.md), [Latency](Latency.md), [Frame pipeline](FramePipeline.md).
- [Performance budget](../Reference/PerformanceBudget.md).
