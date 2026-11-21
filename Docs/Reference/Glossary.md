# Glossary

Terms and abbreviations used in this repository.

| Term | Meaning |
|---|---|
| CBL | Contact-Based Locomotion; the project name |
| Fully physical body state | Narrow claim: horizontal position and velocity are produced by contact impulses. Vertical height, facing, and collision are accounted kinematic channels, not contact-impulse physics. Input and animation never write body state. |
| Contact program | Data that defines a movement technique: pattern, turn curve, impulse profile, force site, surface response |
| Force site | A per-limb point where a contact force may be applied; force, direction, wind-up, follow-through, brake, slip limit. Carried to the PCMF through the motion-contract force/impulse channel. |
| LDF | Locomotion Description Format; the locomotion data package |
| ECS | Entity-Component-System; the kernel delivery contract |
| ABI | Application Binary Interface; the stable C facade |
| POD | Plain old data: trivially copyable, standard layout, no invariants |
| SoA / AoS | Structure of arrays / array of structures |
| CanonicalState | Canonical locomotion state; a 48-byte fixed-point value type; target layout includes facing and vertical height |
| WorkingState | Higher-precision per-step working values and error-feedback residuals |
| AuthorityGrant | Displacement authority: linear and angular momentum, force authority, budget, gating |
| Contact budget | Per-contact normal load and friction capacity for one step |
| Normal load | `N_k`, the share of body weight carried by contact `k` along its normal |
| Solve | Active and passive contact impulse computation |
| QP | Quadratic program; the static equilibrium solver for contact load and friction cones |
| CCD | Continuous collision detection; a host sweep query |
| tps | Ticks per second; the state submission rate |
| Hz | Physics update rate |
| A-1 to A-4 | Performance metrics defined in [PerformanceBudget.md](PerformanceBudget.md) |
| MM | Motion Matching; pose selection from a motion database |
| LMM | Learned Motion Matching; a network-compressed or network-driven MM variant |
| PCMF | Physics-coupled motion field; the target animation architecture: compact field, contact-constrained solve, force feedback |
| Foot lock | Anchoring the support foot and solving IK |
| Ground rebase | Embed-then-lift pose-space grounding |
| Inertialization | Transition that decays a pose offset and velocity difference |
| One-tick latch | Fallback schedule where the kernel reads the previous tick's `MotionReport`; the target path predicts the current report |
| Prediction / correction | Target schedule: predict the current report, serve it to the kernel, then correct with the actual report |
| Absolute anchor slip | Distance between the current foot contact point and the contact point captured when support began; a distance, not a speed. Implemented in the demo per-leg force cut and dedicated slip probes; display grounding is a separate speed gate (see [Slip metric](../Architecture/SlipMetric.md)) |
| Slip ratio | Support-foot displacement or slip speed divided by body displacement or speed; a diagnostic, not the absolute slip |
| MotionQuery | Downward query: body state + reachable trajectory + per-limb force/contact + supports + environment + aim |
| MotionReport | Upward report: pose, phase proposal, anchors, actual travel, absolute slip, force response, quality |
| MotionLedger | Coupling authority, residual, and event ledger |
| Kernel / Blended / Decoupled | Coupling authority modes; `Coupled` is removed or bounded in the target contract |
| Root motion | Root displacement and yaw extracted from an animation clip |
| Distance curve | Authored displacement curve used for in-place clips |
| Contact phase | Per-foot support/swing proposal from the PCMF; kernel contact/force is authoritative |
| Support plane | Confirmed plane under a foot, with point, normal, and confidence |
| Physical channel | Horizontal/contact body state produced by contact impulses |
| Accounted channel | Vertical height, facing, or collision slide with an explicit writer, budget, and failure mode; not contact-impulse physics |
| Phase epoch | Monotonic id for a phase/plan reset/discontinuity |
| Contact pattern | Discrete per-limb windows/order/duty selected with hysteresis; not fractional support |
| Contact plan | Horizon of plant/release ticks, footholds, support schedule, confidence |
| Motion contract | Fixed-capacity `MotionQuery`/`MotionReport`/`ContactPlan`/pose blocks, validation, transport, determinism |
| Field asset | Versioned PCMF binary: basis/coefficients, anchors, metric/temperature, patterns, coverage, retarget, checksum |
| Prediction debt | Predicted minus actual impulse, recorded and repaid or clipped by correction |
| Status matrix | Canonical architecture status table in `Status.md` |
| Borrowed stack | Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule primitives, and assets used as a comparison baseline; not the target architecture |
