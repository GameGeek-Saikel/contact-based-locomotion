# Kernel

The kernel is the only body-state writer. It consumes the previous canonical state, the current intent/grants, and the predicted/current contact plan, and produces the canonical state for the current tick.

**Status: CBL contribution; core implemented, motion-contract target.** The target body is **upright, yaw-only, and quasi-static** for load. Horizontal/contact displacement is contact-impulse physical. Vertical height, facing, collision, and display are **accounted channels** with explicit writers/budgets. There is no CoM offset in the dynamics, no inertia tensor, no pitch/roll, no falling/recovery, and no contact torque. Balance is load distribution over the support polygon, not a rigid-body dynamics result. Ballistic flight, jump, fall, and landing impulse are out of scope; the reference gravity/airborne path is a debug path. The kernel is not a general rigid-body simulator. See [Claim boundary](ClaimBoundary.md), [Status](Status.md), [Positioning](Positioning.md), and [Borrowed components](../Reference/BorrowedComponents.md).

## Model boundary

The load model is quasi-static and vertical. It distributes normal and tangential force over the **loaded limbs** and keeps the CoP inside the support polygon. It has no free-body moment equation and no gravity-moment term. Sole points provide contact frames, support geometry, and slip measurement; they are not independent QP variables. Yaw is an accounted controller channel, not a contact-torque result.

## Single-frame solve

```text
intent -> AuthorityGrant -> contact budget -> impulse / friction -> integrate -> collide-and-slide
```

| Stage | Implementation |
|---|---|
| Authority | `Arbitrate` sorts `AuthorityGrant` values by priority, then act ID. |
| Contact budget | `BuildContactBudget` selects participants, normal load, and friction capacity. |
| Impulse and integration | `SolveContacts` builds the active and passive channels. `StepWithContacts` splits them by source and integrates them, including continuous acceleration and implicit damping; position uses the trapezoidal rule. |
| Displacement | `Slide` performs collide-and-slide. The host owns shape geometry and non-penetration. |
| Ground | The host containment sweep classifies standable surfaces and low obstacles, then probes down after the sweep to place the body proxy on the support. |

## Displacement authority

Input produces a `MotionIntent` plus a traction request. Input never writes displacement.

| Stage | Output |
|---|---|
| Input | `MotionIntent`, traction request |
| Steering intent | World direction and allowed turn rate |
| `AuthorityGrant` arbitration | Ordered grants and the tick speed cap |
| Movement authority | Body velocity, support foot, contact time, support-foot model velocity |
| Support constraint | Requested body velocity |
| Kernel solve | Canonical state |
| Animation | Pose and `MotionReport` |

The reference host stores movement-authority state in `LabMovementAuthority`. That state reads body velocity and support feet from the kernel and contact data. It does not read the input target speed.

`AuthorityGrant` carries linear and angular ownership, force authority, positive power budget, **brake authority** `J_brake_max` (impulse, 1/65536 kg*m/s), and channel gates. Arbitration is deterministic: priority descending, then act ID ascending.

## Stride and support constraints

With one support foot, the stance is a **prescribed-velocity contact boundary**:

```text
v_body = -v_foot_model
J = m * (v_body - v_current)
```

The minus sign is required because the support foot moves backward relative to the body during stance. The impulse `J` closes the gap between the requested and current velocity. Contact budget, friction cone, and power budget can reduce it.

`v_foot_model` is a **feasible interval**, not an arbitrary target. The kernel derives `[v_min, v_max]` from the support actuator force/torque envelope, traction `mu N`, the positive power budget `B_pos`, and brake authority `J_brake_max`. Playback, the contact program, balance, or the planner proposes a value; the kernel clips it. To keep the source auditable, the query/report carry `FootVelocitySource` (`Playback`, `ContactProgram`, `Balance`, `Planner`) and an `AuthorityTag`, plus the authored fraction and clipping flag.

This is not a free rigid-body contact: the feasible interval is the input to the boundary. The animation, contact program, terrain, balance, or playback can propose it, but none writes canonical state or force. The causal claim is "animation cannot write canonical state; it modulates phase and a clipped station-foot interval, which the station boundary turns into impulses." See [Claim boundary](ClaimBoundary.md).

Falsification: at fixed `mu` and `P_act`, scale the authored foot speed by 2x. The body-speed response must be sublinear/saturating, and the report must show the authored fraction and the clipping source. A linear response means the station authority was bypassed.

During a support gap (including run flight) there is no support foot. The requested speed equals the current speed, so horizontal momentum carries the body. This is not a ballistic vertical trajectory; vertical flight/jump/fall are out of scope.

Walk and strafe use the input target plus a dual-support correction:

- The correction is the load-weighted average of the reverse foot speed.
- The blend weight is 0.5 for forward and diagonal gaits, and 0.75 for strafe.
- The secondary foot uses a world anchor and two-bone IK. Its residual never enters body velocity.

Do not drive body velocity from a single support foot. A single-foot constraint fails opposite-input, quick-stop, and continuous-direction probes because in-place clips lag the new direction during a transition.

## Contact load model

The load model distributes quasi-static vertical force over the loaded limbs. Let `C_limb` be the number of loaded limbs and `ContactCount` the number of loaded sole points; the two are separate. The QP variables are per loaded limb: normal load `N_l` and tangential force `t_l`. Sole points are geometry/contact-frame/slip data, not independent QP variables.

| Condition | Model |
|---|---|
| `C_limb <= 2`, normals within `NormalDeviationTol`, and analytic CoP inside the support polygon | Analytic load share |
| `C_limb >= 3`, normal spread above `NormalDeviationTol`, or analytic CoP outside the support polygon | Per-limb CoP/support-polygon QP; mandatory |
| QP infeasible, or not converged within the iteration cap | `EquilibriumInfeasible`: hold confirmed support, no propulsion from unresolved contacts, report, and replan/fallback after `K_infeasible` ticks |

For one or two loaded limbs with a common normal, the analytic candidate is

```text
N_l = m g cos(theta_l) / C_limb
```

with tangential force chosen within the friction cone. **Single support is always feasible**: `N = m g cos(theta)` with slope tangentials inside the cone; it never fails closed merely because there is one contact.

The analytic candidate is accepted only if its CoP lies inside the support polygon:

```text
f_l = N_l n_l + t_l
p_CoP = sum_l (f_l^z / (m g)) p_l
dist(p_CoP, P) / r_in <= CoPResidualTol
```

`P` is the convex hull of the loaded sole contact points projected on the support plane, `r_in` is its inradius, and `CoPResidualTol` defaults to 0.05 (5% of the inradius), with a floor of 2 mm. The tolerance is a distance relative to the polygon, not a torque arm.

The QP is:

```text
minimize    sum_l [ w_n (N_l - N_l^0)^2 + w_t ||t_l||^2 ]
subject to  sum_l (N_l n_l + t_l)_z = m g
            p_CoP = sum_l ((N_l n_l + t_l)_z / m g) p_l
            p_CoP in P
            N_l >= 0
            ||t_l|| <= mu_s,l N_l              (sticking)
            t_l = -mu_l N_l s_hat_l            (sliding)
```

`N_l^0` is the analytic/warm-start load. The CoP constraint is linear in the per-limb forces because `p_l` is the chosen contact-frame point and total vertical force is `m g`. The QP has **no moment equation and no CoM term**. Sticking contacts use the static cone; sliding contacts use the kinetic cone with `mu_l <= mu_s` and slip direction `s_hat_l`; transitions use hysteresis. Only loaded limbs enter the active set, ordered by `ContactPointId` ascending then `LimbId` lower first, so the result is deterministic.

A feasible distribution always exists for a supported upright body with non-negative normal loads and a support polygon containing the CoP; the kernel fails closed only when no such distribution exists. On infeasibility it keeps confirmed support, produces no propulsion from unresolved contacts, reports `EquilibriumInfeasible`, and requests a replan/fallback after `K_infeasible` ticks rather than stalling all movement by default. `LoadShare` (`f_l^z / m g`) and `CoP` are contract fields and are validated inside the polygon.

Contact torque is not modeled; there is no contact-torque field and no angular momentum equation in the load solve. Yaw is an accounted non-contact channel with its own controller and ledger. See [Numeric model](../Reference/NumericModel.md) and [Motion contract](Contract.md).

## Energy and brake authority

The per-tick active budget is `B_pos = max(0, P_act) * dt`. It bounds **positive** work added by the active/contact solve; it is not a bound on the magnitude of energy change. A brake request is capped by a separate brake authority `J_brake_max = min(J_brake_grant, J_traction)`, where `J_traction` is the friction/traction capacity of the confirmed support set over the tick. A negative-work impulse removes energy and is not zeroed at high speed or downhill. Only actuator `BrakeWork` may feed `RegenStored`; `FrictionDissipation` and `ContactImpactLoss` are always dissipative and never regenerate. A `RegenGrant` releases at most `eta * RegenStored` into `RegenWorkIn`, which is not automatically added to `B_pos`. Prediction debt is an impulse with `D_max`, `T_repay`, and dimensionless `r_max`; if `B_pos = 0` and `D != 0`, the correction is clipped/carried and `DebtUnrepaid` is set. A non-finite input is rejected; a negative `P_act` yields `B_pos = 0` and is flagged. See [Numeric model](../Reference/NumericModel.md).

## Ground channel

The kernel decides what blocks movement. The host sweep treats standable surfaces (`n·up >= MaxSlopeCos`) and low obstacles within the step height as ground, not as walls. After the horizontal sweep, the host probes once more for a support surface and places the body proxy on it. `DemoGroundFollowConfig` and `SupportPolicy` hold the slope and step limits.

Vertical height is an **accounted kinematic channel**, not a contact impulse. The support-height plan books lift work `W_lift = m g Δh`; there is no free potential-energy change. A missing support holds/falls back rather than inventing a surface. See [Claim boundary](ClaimBoundary.md). Shape geometry stays in `Slide.h`; the kernel remains geometry-free.

## Host trust and evidence

The kernel is geometry-free and trusts the host for geometry queries, support classification, surface velocity, and load/CoP evidence. The trust is bounded, not absolute:

| Evidence | Required check |
|---|---|
| Contact point/normal/frame | Finite, unit normal, plane/frame id in range, point within the declared footprint |
| Support reach | Footprint at least `MinSupportArea`; point within the limb's reach envelope |
| Surface velocity | Finite and within `MaxSurfaceSpeed`; a moving-platform velocity is consistent with its probe id |
| Load share | Non-negative, sums to 1 within one quantum, and includes every participant |
| Probe/snapshot identity | Host probe id and snapshot hash match the query; a mismatch rejects the snapshot |
| Load/CoP | CoP inside the support polytope; otherwise the host evidence is rejected |

The kernel does not reconstruct physics from a malformed host. A missing or out-of-envelope evidence set rejects the affected contact/plan, produces no propulsion from it, keeps the last confirmed support, and sets a quality flag. Host probe/snapshot hashes are part of the replay bundle. The supported envelope is 8 limbs x 4 sole points, a bounded probe count, and the morphology profile's reach/footprint limits; a host that exceeds it is out of contract. See [Motion contract](Contract.md) and [Claim boundary](ClaimBoundary.md).

## Contact program

A movement technique is selected by data, not by a code branch:

| Data | Source | Effect |
|---|---|---|
| `LocomotionPattern` | `Cbl/Core/Locomotion/LocomotionPattern.h` | Contact-driven or non-contact regime, balance constraint, posture and angular freedom, target speed, force/power envelope, traction, contact gate, support policy |
| `TurnConstraint` | Inside the pattern | Acceleration curve `a(v) = A0 + A1 v + A2 v²`, pivot acceleration and speed, yaw-rate cap |
| `ImpulseProfile` | `Cbl/Core/Locomotion/ImpulseProfile.h` | Force cap, charge, minimum hold, target speed, release policy, budget owner, phase mask |
| Per-limb force site | LDF `ForceSite`; carried in motion contract | Force, direction, wind-up, follow-through, brake coefficient, slip limit |
| Medium and surface | LDF media and host material table | Gravity, buoyancy, drag, friction, resistance |

The solver contains no species branch. Adding a movement technique is a data change; adding a morphology is a channel-count and asset change. Per-limb force sites are contact-program data and are carried to the PCMF through the contract; a unified authoring tool and runtime hot reload are future work.

## Morphology

The coupling contract carries up to eight per-limb channels. The contact budget, support frame, and solve iterate contacts; they do not know whether the channels are legs, arms, or something else. Contract neutrality is not field neutrality: a topology/retarget map and scaled gates are required for a non-humanoid PCMF. See [Motion contract](Contract.md). `Test/Morphology/HexapodTest.cpp` runs a six-leg **static stance** through the same budget, support, solve, and coupling path; it is not a dynamic gait result. `LocomotionPattern::MakeHexapodPattern` is data: six force points, support-polygon balance, full posture and angular freedom.

The limit is asset-side: the reference demo has humanoid animation. A non-humanoid production still needs retargeting, contact annotation, and a pose source for that body.

## Guarantees

| # | Guarantee | Evidence |
|---|---|---|
| K1 | The same input sequence produces the same state sequence. | Replay, golden vectors, tick-rate matrix |
| K2 | State has value semantics. `Step` is a pure function. | Static checks, rollback tests |
| K3 | The physics update rate is constant. Submission and render rates are independent. | `StepSchedule` |
| K4 | The friction angle decides whether the character stands or slides. | Contact budget and slope acceptance |
| K5 | The kernel link closure contains CNL and xxHash. | Configure-time dependency check |
| K6 | State layout and the C ABI are stable. | POD assertions, C ABI tests |
| K7 | The kernel fixed-point path is bitwise; the closed-loop PCMF is replay-deterministic, not bitwise. | [Motion contract](Contract.md); [Claim boundary](ClaimBoundary.md) |
| K8 | Three or more loaded limbs, materially different normals, or an analytic CoP outside the polygon use the per-limb CoP QP; single support is always feasible; infeasibility holds support and reports. | `ContactEquilibrium` tests; target trigger in the motion contract |
| K9 | The active energy budget bounds positive work only; braking removes energy under separate brake authority and books to the energy ledger. | `EnergyBudgetTest`; target braking rule |

## Coupling interface

The target is one `MotionQuery` / `MotionReport` motion contract. The kernel fields remain the base block; phase, plan, support, force, and pose data live in fixed-capacity blocks with schema and layout checks.

Downlink:

- Body state: position (1/4096 m), velocity, facing, vertical height, mode, mode epoch, `FieldEpoch`, `SkeletonId`, contact summary.
- Contact geometry: support planes (point, normal, confidence, material, friction, normal force, load share, traction budget, anchor age), per-point contact frames (frame id, plane id, sole-point index, point, normal, gradient), `SupportSchedule`, and `FootholdCandidates`.
- Plan: `TickKind`, `AppliedPlanId`, `ProposedPlanId`, `PlanValidFrom/To`, `PlanLeaseTicks`, `LeaseRemaining`, per-limb contact state, chosen footholds, contact frame ids, flags.
- Per-limb physical data: phase confirmed by contact, contact ticks, normal/tangential force, propulsion impulse, force charge/windup, contact lag, slip speed/ratio, available traction, authority scale, support polygon/CoP.
- Reachable trajectory: six or more samples at 0.2, 0.4, 0.6, 0.8, 1.0, and 1.2 s. Each sample carries position, velocity, facing, contact-phase mask, available acceleration/traction, required impulse, and saturation flags. It is integrated under the physical envelope, not from an input target.
- Environment and aim: current footprints, heights, confidence, aim/torso target, host hints in a separate non-physical block.

Uplink:

- Pose and phase proposal: per-limb `ProposedPhase`, confidence, and proposal-vs-confirmed flag. The kernel's contact/force state remains authoritative; a proposal cannot veto a valid contact.
- Anchors: stable world anchor while planted, anchor age, plant id, release reason, absolute anchor slip, per-plant maximum, foot travel.
- Displacement report: actual canonical root delta/yaw and travel from the evaluated pose, not authored speed times playback.
- Display: `DisplayRootResidual`, cumulative per-tick/per-plant ledger, caps, flags. Display-only; never canonical.
- Corrections: bounded pose correction, next-step contact/force correction, prediction flags/age, contact-state and contact-hole records, prediction debt, energy ledger, quality flags.

The coupling layer never writes canonical state. It may apply a bounded pose offset, a bounded display-root residual, and a bounded next-step contact/force correction; these pass authority and energy checks. The predictor serves the current report against the applied plan and caps predicted impulse; the actual report corrects it. Phase and contact-plan fields are defined in [Phase model](PhaseModel.md) and [Contact plan](ContactPlan.md); the full field table, capacities, validation, and determinism scope are in [Motion contract](Contract.md). See [Coupling](Coupling.md) and [Latency](Latency.md).

## Implementation

| Capability | Location |
|---|---|
| Canonical state, time, integration | `Cbl/Core/Physics`, `Cbl/Core/Time` |
| Contact budget, solve, support frame | `Cbl/Core/Contacts` |
| Collide-and-slide, steps, teleport | `Cbl/Core/Contacts/Slide.h` |
| Authority arbitration, input merge, impulse profiles | `Cbl/Core/Locomotion` |
| LDF load and bake | `Cbl/Core/Data` |
| Coupling contract and scheduler | `Cbl/Coupling` |
| Host containment and height plan | `Demo/Reference/Host/Backend` |
| Six-leg slice | `Test/Morphology/HexapodTest.cpp` |

The normative kernel model is the LaTeX paper in [the paper directory](../Paper/README.md). For modules and dependencies, see [Kernel architecture](../Reference/KernelArchitecture.md). For quanta and error bounds, see [Numeric model](../Reference/NumericModel.md). For the stable interface, see [C ABI](../Reference/CAbi.md). For the PCMF specification and acceptance gates, see [Motion adaptation](MotionAdaptation.md) and [PCMF acceptance gates](AnimationSystemReview.md). For the claim boundary, phase/plan, contract, field asset, and status, see [Claim boundary](ClaimBoundary.md), [Phase model](PhaseModel.md), [Contact plan](ContactPlan.md), [Motion contract](Contract.md), [Field asset](FieldAsset.md), and [Status](Status.md).
