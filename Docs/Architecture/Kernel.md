# Kernel

The kernel is the only writer of body displacement. It consumes the previous canonical state, the current intent and grants, and the previous contact snapshot. It produces the canonical state for the current tick.

**Status: CBL contribution.** This is the fully physical part of the system: every meter of displacement is produced by the contact-impulse solve. It is not a general rigid-body simulator. The animation runtime is a borrowed demo stack; see [Positioning](Positioning.md) and [Borrowed components](../Reference/BorrowedComponents.md).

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

`AuthorityGrant` carries linear and angular ownership, force authority, power budget, and channel gates. Arbitration is deterministic: priority descending, then act ID ascending.

## Stride and support constraints

With one support foot, body velocity follows the reverse support-foot velocity in model space:

```text
v_body = -v_foot_model
J = m * (v_body - v_current)
```

The minus sign is required because the support foot moves backward relative to the body during stance. The impulse `J` closes the gap between the requested and current velocity. Contact budget, friction cone, and power budget can reduce it.

During flight there is no support foot. The requested speed equals the current speed, so momentum alone carries the body.

Walk and strafe use the input target plus a dual-support correction:

- The correction is the load-weighted average of the reverse foot speed.
- The blend weight is 0.5 for forward and diagonal gaits, and 0.75 for strafe.
- The secondary foot uses a world anchor and two-bone IK. Its residual never enters body velocity.

Do not drive body velocity from a single support foot. A single-foot constraint fails opposite-input, quick-stop, and continuous-direction probes because in-place clips lag the new direction during a transition.

## Contact load model

For a load-share budget with `C` participants:

```text
N_k = (m * g / C) * cos(theta_k)
```

The drive is applied along the tangent plane `t`. Gravity feed-forward cancels the tangential component `g·t_z`, and the request is capped by the static friction cone. Support constrains the normal direction only.

`BudgetModel::Equilibrium` solves the static contact problem as a convex QP:

```text
Σ_k (N_k * n_k + t_k) = m * g * e_z
Σ_k r_k × (N_k * n_k + t_k) = 0
N_k >= 0
||t_k|| <= mu_k * N_k
```

Flat ground and a single slope reduce to the analytic load share. Heterogeneous normals and four or more contacts use the same QP.

## Ground channel

The kernel decides what blocks movement. The host sweep treats standable surfaces (`n·up >= MaxSlopeCos`) and low obstacles within the step height as ground, not as walls. After the horizontal sweep, the host probes once more for a support surface and places the body proxy on it. `DemoGroundFollowConfig` and `SupportPolicy` hold the slope and step limits.

Shape geometry stays in `Slide.h`. The kernel remains geometry-free.

## Contact program

A movement technique is selected by data, not by a code branch:

| Data | Source | Effect |
|---|---|---|
| `LocomotionPattern` | `Cbl/Core/Locomotion/LocomotionPattern.h` | Contact-driven or non-contact regime, balance constraint, posture and angular freedom, target speed, force/power envelope, traction, contact gate, support policy |
| `TurnConstraint` | Inside the pattern | Acceleration curve `a(v) = A0 + A1 v + A2 v²`, pivot acceleration and speed, yaw-rate cap |
| `ImpulseProfile` | `Cbl/Core/Locomotion/ImpulseProfile.h` | Force cap, charge, minimum hold, target speed, release policy, budget owner, phase mask |
| Per-limb force site | Host tuning; `Demo/App/AnimationLab/Lab/LabState.h` | Force, direction, wind-up, follow-through, brake coefficient, slip limit |
| Medium and surface | LDF media and host material table | Gravity, buoyancy, drag, friction, resistance |

The solver contains no species branch. Adding a movement technique is a data change; adding a morphology is a channel-count and asset change. Per-limb force sites are contact-program data and are carried to the PCMF through the contract; a unified authoring tool and runtime hot reload are future work.

## Morphology

The coupling contract carries up to eight per-limb channels. The contact budget, support frame, and solve iterate contacts; they do not know whether the channels are legs, arms, or something else. `Test/Morphology/HexapodTest.cpp` runs a six-leg stance through the same budget, support, solve, and coupling path. `LocomotionPattern::MakeHexapodPattern` is data: six force points, support-polygon balance, full posture and angular freedom.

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

## Coupling interface

The target is a versioned `MotionQueryV2` / `MotionReportV2` contract. The V1 layout remains readable for compatibility; new fields live in a fixed-capacity extension with a schema version and layout checks.

Downlink:

- Body state: position, velocity, facing, vertical height, mode, mode epoch, contact summary.
- Contact geometry: support planes, normals, points, confidence, material, friction, normal force, load share, traction budget, anchor age.
- Per-limb physical data: phase confirmed by contact, contact ticks, normal/tangential force, propulsion impulse, force charge/windup, contact lag, slip speed/ratio, available traction, authority scale, support polygon/CoP.
- Reachable trajectory: six or more samples at 0.2, 0.4, 0.6, 0.8, 1.0, and 1.2 s. Each sample carries position, velocity, facing, contact-phase mask, available acceleration/traction, required impulse, and saturation flags. It is integrated under the physical envelope, not from an input target.
- Environment and aim: current footprints, heights, confidence, aim/torso target, host hints in a separate non-physical block.

Uplink:

- Pose and phase proposal: per-limb `ProposedPhase`, confidence, and proposal-vs-confirmed flag. The kernel's contact/force state remains authoritative; a proposal cannot veto a valid contact.
- Anchors: stable world anchor while planted, anchor age, plant id, release reason, absolute anchor slip, per-plant maximum, foot travel.
- Displacement report: actual root delta/yaw and travel from the evaluated pose, not authored speed times playback.
- Corrections: bounded pose correction, next-step contact/force correction, prediction flags, prediction age, quality flags.

The coupling layer never writes canonical state. It may apply a bounded pose offset and send a bounded next-step contact/force correction; both pass authority and energy checks. The predictor serves the current report; the actual report corrects it. See [Coupling](Coupling.md) and [Latency](Latency.md).

## Implementation

| Capability | Location |
|---|---|
| Canonical state, time, integration | `Cbl/Core/Physics`, `Cbl/Core/Time` |
| Contact budget, solve, support frame | `Cbl/Core/Contacts` |
| Collide-and-slide, steps, teleport | `Cbl/Core/Contacts/Slide.h` |
| Authority arbitration, input merge, impulse profiles | `Cbl/Core/Locomotion` |
| LDF load and bake | `Cbl/Core/Data` |
| Coupling contract and scheduler | `Cbl/Core/Coupling` |
| Host containment and height plan | `Cbl/Host/Backend` |
| Six-leg slice | `Test/Morphology/HexapodTest.cpp` |

The normative kernel model is the LaTeX paper in [the paper directory](../Paper/README.md). For modules and dependencies, see [Kernel architecture](../Reference/KernelArchitecture.md). For quanta and error bounds, see [Numeric model](../Reference/NumericModel.md). For the stable interface, see [C ABI](../Reference/CAbi.md). For the PCMF design and review, see [Motion adaptation](MotionAdaptation.md) and [Animation system review](AnimationSystemReview.md).
