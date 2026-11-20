# Claim boundary

This page is the claim boundary for the target architecture. The kernel is fully physical for the horizontal/contact channel; vertical height, facing, and collision are **accounted kinematic channels**, not contact impulses. Each channel has an explicit writer, actuator, budget, and failure mode.

## Physical channel

| Channel | Writer | Actuator | Accounting | Failure |
|---|---|---|---|---|
| Horizontal X/Y body displacement | Kernel | Contact impulses after authority, contact budget, friction cone, positive power budget, brake authority, and collision | Signed energy projection with a capped regenerative sink; `NoSpeedGain` | No support -> no propulsion; budget/slip/brake flags |
| Support/contact state | Kernel | Contact probes, normal load, friction capacity, equilibrium QP | Contact budget; static/kinetic cone; mandatory QP at 3+ contacts or heterogeneous normals | Missing/ambiguous/non-converged support -> fail closed, no invented contact |
| Horizontal velocity | Kernel | Same as above | Impulse/momentum ledger; brake removal | Saturation and slip reported |

The kernel writes horizontal body state. Input produces intent and a traction request; the PCMF produces pose, phase proposal, anchors, and a report. Neither writes horizontal body state.

## Accounted kinematic channels

| Channel | Writer | Actuator | Budget/accounting | Failure |
|---|---|---|---|---|
| Vertical height | Kernel height plan (host sweep/probe in the reference) | Support-height plan; body proxy placed on the support; normal velocity absorbed | Lift work `W_lift = m g Δh` is booked; no potential-energy change outside the budget | Missing support -> hold/fallback, no free lift; step height capped |
| Facing / yaw | Kernel yaw controller | Turn authority/constraint; contact torque is not modeled | Angular momentum `ΔL = τ Δt`; turn-rate and traction caps | Saturation, slip, or blocked turn; no silent yaw write |
| Collision response | Kernel | Collide-and-slide; normal impulse and kinematic tangential slide | Normal impulse/energy; slide is an accounted kinematic projection | Tunneling/penetration fallback; blocked state |
| Display root | Display stage | Bounded `DisplayRootResidual` on top of the canonical body proxy | Per-tick and per-plant caps; cumulative ledger | Clamp and flag; canonical state never moves |

These channels are **not** claimed as contact-impulse physics. They are accounted: the design names the writer, the energy/momentum budget, and the fallback. A future version may promote height/facing to contact constraints with impulses; until then the claim stays horizontal/contact-physical. Contact torque is not part of the model: the equilibrium QP's moment equation is a static wrench balance, not a yaw-dynamics claim.

### Display root

The canonical body proxy is the kernel position plus accounted height/facing. The display root is `canonical body proxy + DisplayRootResidual`. The residual is produced by one display stage, is bounded per tick and per plant, and is accumulated in a ledger. It cannot write canonical position, velocity, facing, height, query fields, support, contact, or anchors. Replay stores the residual and its ledger.

The borrowed display grounding and the `--rm` root-motion path are debug/comparison paths. They are outside target authority, replay, and acceptance, and acceptance runs with both disabled.

### Energy ledger

The energy ledger separates `ActuatorWorkIn` (nonnegative positive work), `GravityWork`, `ContactWork`, `BrakeWork` (non-positive), `RegenStored`, `Dissipated`, `LiftWork`, `LiftActuatorBudget`, and `CollisionLoss`/`SlideDissipation`. `B_pos` bounds positive work only; braking is bounded by brake authority and the stopping impulse, not by `B_pos`. The regenerative sink is capped per tick and per plant; excess is dissipated. A brake-only tick cannot increase body energy. The `AngularMomentumLedger` records `YawImpulseIn`, `ReactionImpulse`, `ContactTorqueImpulse` (zero in v2), `YawMomentum`, and `YawCap`; the reaction is accounted, not a contact torque. See [Numeric model](../Reference/NumericModel.md).

## Stance boundary

The stance is a **prescribed-velocity contact boundary**, not a free rigid body. For a support foot:

\[
v_{\text{body}} = -v_{\text{foot,model}}, \qquad
J = m(v_{\text{body}} - v_{\text{current}}).
\]

Dual support blends the reverse foot velocities with load weights. The host writes the reverse foot-to-body velocity into the contact snapshot as surface velocity. The kernel turns the prescribed boundary into contact impulses; the source of the target is the contact program, terrain, balance, or playback. This is intentionally causal: the animation cannot write canonical state, but it influences the state through this boundary and the accounted impulses.

### Velocity source

| Source | What it provides | Where it enters | What it must not do |
|---|---|---|---|
| Contact program | Support policy, force/impulse envelope, gait | Kernel authority/contact plan | Write body state |
| Terrain | Support planes, slope, step height, surface velocity | Contact probes/support plan | Invent support |
| Balance | Support polygon/CoP, load target | Kernel contact budget/PCMF pose | Add horizontal momentum |
| Playback/animation | Foot motion, phase proposal, stride timing | Stance boundary, phase proposal | Bypass the contact budget |

The null-backend test is the causal check: with a null pose backend, the kernel must not gain speed without a valid contact and the PCMF must not write body state. The prescribed-velocity boundary is documented so the result is not mistaken for a free rigid-body simulation.

## Determinism scope

| Scope | Guarantee |
|---|---|
| Kernel fixed-point step | Bitwise across supported platforms; golden vectors |
| Kernel floating step | Reproducible on the same binary/platform |
| PCMF field/solve | Canonicalized decision record: top-k index order, quantized weights/phase, fixed iteration order, LOD/mode, applied/proposed plan ids, field/skeleton epoch |
| Full closed loop | Replay includes predicted report, tick kind, plan draft/commit or lease-extension record and validity, phase/field/skeleton epoch, host probe/snapshot hash, snapshot age, job schedule/LOD, FP mode, prediction-debt ledger, contact holes, energy and angular ledgers, display-root residual, and corrections |

A floating PCMF in the loop does not inherit the kernel's bitwise guarantee. The full-system claim is **deterministic replay of the recorded decision set and host-probe evidence**, not bitwise equality of floating math across platforms.

### Host trust

The host is trusted for geometry, support, surface velocity, and load/CoP evidence within the supported envelope: 8 limbs, 4 sole points per limb, bounded probe count, declared footprint/reach, and a valid probe/snapshot hash. The kernel validates units, ranges, footprint/reach, surface-speed bound, load-share sum, CoP containment, and hash identity; it does not reconstruct a physically consistent world from malformed evidence. A rejected evidence set produces no propulsion and a quality flag, not invented support.

## Claim table

| Claim | Status |
|---|---|
| Horizontal/contact displacement is contact-impulse physical | Target; kernel core implemented |
| Vertical height, facing, collision are accounted kinematic channels | Target design; reference path provides the accounting |
| Contact torque does not drive yaw; yaw is accounted | Target claim; consistent with the current kernel |
| Multi-contact load uses the equilibrium QP and fails closed | QP implemented/tested; mandatory trigger is a v2 target |
| Positive work is budgeted; braking removes energy under separate authority | Target rule; implemented energy path predates the braking change |
| Animation cannot write canonical body state | Target contract invariant |
| Display root cannot write canonical body state | Target contract invariant |
| Animation influences through the stance boundary and accounted impulses | Target design |
| Current-tick contact input is limited to steady support and plan-confirmed speculative contact; other transitions record holes | Target design; steady support is the only zero-age claim |
| Full-system bitwise determinism | Not claimed; the kernel fixed-point path is bitwise |
| PCMF data/performance/terrain gates | Design gates, not measured |

## Related documents

- [Phase model](PhaseModel.md): phase algebra used by prediction and contact.
- [Contact plan](ContactPlan.md): foothold/support schedule.
- [Contract v2](ContractV2.md): fields, validation, determinism scope.
- [Kernel](Kernel.md): stance boundary and contact model.
- [Motion adaptation](MotionAdaptation.md): PCMF field/solve.
- [Performance budget](../Reference/PerformanceBudget.md): end-to-end crowd budget.
