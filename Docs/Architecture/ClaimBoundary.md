# Claim boundary

This page is the claim boundary for the target architecture.

## Model boundary

The target body model is **upright, yaw-only, and quasi-static** for load. It has no CoM offset in the dynamics, no inertia tensor, no pitch/roll, no falling or recovery, and no contact torque. "Fully physical" applies only to the horizontal/contact channel: position and horizontal velocity come from contact impulses. Vertical height is an accounted support-height plan; yaw is an accounted controller channel; collision slide is accounted; display motion is a bounded residual.

Balance is a load-distribution and support-polygon result, not a rigid-body dynamics result. The load model distributes vertical force over loaded limbs and keeps the CoP inside the support polygon; it does not solve a free-body moment balance. Ballistic flight, jump, fall, and landing impulse are **out of scope** for the target. The reference demo's gravity/airborne path is a reference/debug path, not a target behavior.

## Physical channel

| Channel | Writer | Actuator | Accounting | Failure |
|---|---|---|---|---|
| Horizontal X/Y body displacement | Kernel | Contact impulses after authority, contact budget, friction cone, positive power budget, brake authority, and collision | Signed energy projection with a capped regenerative sink; `NoSpeedGain` | No support -> no propulsion; budget/slip/brake flags |
| Support/contact state | Kernel | Contact probes, per-limb normal load, friction capacity, support-polygon CoP QP | Contact budget; static/kinetic cone; QP on 3+ loaded limbs, materially different normals, or CoP outside the polygon | No feasible load distribution -> `EquilibriumInfeasible`, hold confirmed support, no propulsion, replan; no invented contact |
| Horizontal velocity | Kernel | Same as above | Impulse/momentum ledger; brake removal | Saturation and slip reported |

The kernel writes horizontal body state. Input produces intent and a traction request; the PCMF produces pose, phase proposal, anchors, and a report. Neither writes horizontal body state.

## Accounted kinematic channels

| Channel | Writer | Actuator | Budget/accounting | Failure |
|---|---|---|---|---|
| Vertical height | Kernel height plan (host sweep/probe in the reference) | Support-height plan; body proxy placed on the support; normal velocity absorbed | Lift work `W_lift = m g Δh` is booked under `LiftActuatorBudget`; no potential-energy change outside the budget | Missing support -> hold/fallback, no ballistic motion; step height capped |
| Facing / yaw | Kernel yaw controller | Turn authority/constraint; contact torque is not modeled | Angular momentum `ΔL = τ Δt`; turn-rate and traction caps | Saturation, slip, or blocked turn; no silent yaw write |
| Collision response | Kernel | Collide-and-slide; normal impulse and kinematic tangential slide | Normal impulse/energy; slide is an accounted kinematic projection | Tunneling/penetration fallback; blocked state |
| Display root | Pose/display stage | `PoseCorrection` + `DisplayRootResidual` on top of the canonical body proxy | One visible-offset cap per tick and per plant; cumulative ledger | Clamp and flag; canonical state never moves |

These channels are **not** claimed as contact-impulse physics. They are accounted: the design names the writer, the energy/momentum budget, and the fallback. Contact torque is not part of the model; the QP has no moment equation. The load model is quasi-static vertical equilibrium plus a CoP support-polygon constraint, not a rigid-body balance solve. A future version may add pitch/roll/falling or contact torque; until then the claim stays horizontal/contact-physical.

### Display root

The canonical body proxy is the kernel position plus accounted height/facing. The visible root is `canonical_body_proxy + PoseCorrection + DisplayRootResidual`; `RootDelta` is canonical only and `PoseRootOffset` is reported separately. There is no independent solver `delta_r`. The total visible offset is bounded per tick and per plant and accumulated in one ledger. No component can write canonical position, velocity, facing, height, query fields, support, contact, or anchors. Replay stores all components and their ledger.

The borrowed display grounding and the `--rm` root-motion path are debug/comparison paths. They are outside target authority, replay, and acceptance, and acceptance runs with both disabled.

### Energy ledger

The energy ledger separates `ActuatorWorkIn` (nonnegative positive work), `GravityWork`, `ContactWork`, `BrakeWork` (non-positive actuator work), `FrictionDissipation`, `ContactImpactLoss`, `RegenStored`, `RegenWorkIn`, `RegenGrant`, `Dissipated`, `LiftWork`, and `LiftActuatorBudget`. Only `BrakeWork` may feed `RegenStored`; friction and impact never regenerate. A `RegenGrant` releases at most `eta * RegenStored` into `RegenWorkIn`, which is not automatically added to `ActuatorWorkIn` or `B_pos`. `B_pos` bounds positive work only; braking is bounded by brake authority and the stopping impulse, not by `B_pos`. A brake-only tick cannot increase body energy. Prediction debt is an impulse with `D_max`, `T_repay`, and `r_max`; `B_pos = 0, D != 0` clips/flags rather than repaying with hidden work. The `AngularMomentumLedger` records `YawImpulseIn`, `ReactionImpulse`, `ContactTorqueImpulse` (zero in the motion contract), `YawMomentum`, and `YawCap`; the reaction is accounted, not a contact torque. See [Numeric model](../Reference/NumericModel.md).

## Stance boundary

The stance is a **prescribed-velocity contact boundary**, not a free rigid body. For a support foot:

\[
v_{\text{body}} = -v_{\text{foot,model}}, \qquad
J = m(v_{\text{body}} - v_{\text{current}}).
\]

Dual support blends the reverse foot velocities with load weights. The host writes the reverse foot-to-body velocity into the contact snapshot as surface velocity. The kernel turns the prescribed boundary into contact impulses.

`v_foot_model` is not an arbitrary input. The kernel clips it to a feasible interval `[v_min, v_max]` derived from actuator force/torque, traction `mu N`, the positive power budget `B_pos`, and brake authority `J_brake_max`. Playback, the contact program, balance, or the planner proposes the target; the kernel alone clips it. The query/report carry `FootVelocitySource` (`Playback`, `ContactProgram`, `Balance`, `Planner`) and an `AuthorityTag` so the authored fraction is observable. This is intentionally causal: animation cannot write canonical state, and it does not write force; it influences state through phase, foot velocity, the station boundary, and accounted impulses.

Falsification: at fixed `mu` and `P_act`, scale the authored foot speed by 2x. The body-speed response must be sublinear/saturating, and the report must show the authored fraction and the clipping source. A response that scales linearly means the station authority is bypassed.

### Velocity source

| Source | What it provides | Where it enters | What it must not do |
|---|---|---|---|
| Contact program | Support policy, force/impulse envelope, gait (`FootVelocitySource=ContactProgram`) | Kernel authority/contact plan | Write body state |
| Terrain | Support planes, slope, step height, surface velocity | Contact probes/support plan | Invent support |
| Planner | Foothold/support schedule (`FootVelocitySource=Planner`) | Contact plan/station proposal | Bypass the feasible interval |
| Balance | Support polygon/CoP, load target (`FootVelocitySource=Balance`) | Kernel contact budget/PCMF pose | Add horizontal momentum |
| Playback/animation | Foot motion, phase proposal, stride timing (`FootVelocitySource=Playback`) | Feasible-interval proposal, phase proposal | Bypass the contact budget or write force |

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
| Multi-contact load uses a per-loaded-limb CoP/support-polygon QP; single support is always feasible | Target design; QP implemented for multi-contact cases |
| Positive work is budgeted; braking removes energy under separate authority | Target rule; implemented energy path predates the braking change |
| Animation cannot write canonical body state | Target contract invariant |
| Display root cannot write canonical body state | Target contract invariant |
| Animation influences through phase and a clipped station-foot interval, not through force or body state | Target design |
| Upright, yaw-only, quasi-static load model; no CoM/inertia/pitch/roll/falling | Target claim boundary |
| Ballistic flight, jump, fall, and landing impulse | Out of scope; reference gravity path is debug only |
| Current-tick contact input is limited to steady support and plan-confirmed speculative contact; other transitions record holes | Target design; steady support is the only zero-age claim |
| Full-system bitwise determinism | Not claimed; the kernel fixed-point path is bitwise |
| PCMF data/performance/terrain gates | Design gates, not measured |

## Related documents

- [Phase model](PhaseModel.md): phase algebra used by prediction and contact.
- [Contact plan](ContactPlan.md): foothold/support schedule.
- [Motion contract](Contract.md): fields, validation, determinism scope.
- [Kernel](Kernel.md): stance boundary and contact model.
- [Motion adaptation](MotionAdaptation.md): PCMF field/solve.
- [Performance budget](../Reference/PerformanceBudget.md): end-to-end crowd budget.
