# Glossary

Terms and abbreviations used in this repository.

| Term | Meaning |
|---|---|
| CBL | Contact-Based Locomotion; the project name |
| Fully physical displacement | Body displacement produced only by the contact-impulse solve; animation and input never write the canonical state |
| Contact program | Data that defines a movement technique: pattern, turn curve, impulse profile, force site, surface response |
| Force site | A per-limb point where a contact force may be applied; force, direction, wind-up, follow-through, brake, slip limit |
| LDF | Locomotion Description Format; the locomotion data package |
| ECS | Entity-Component-System; the kernel delivery contract |
| ABI | Application Binary Interface; the stable C facade |
| POD | Plain old data: trivially copyable, standard layout, no invariants |
| SoA / AoS | Structure of arrays / array of structures |
| CanonicalState | Canonical locomotion state; a 48-byte fixed-point value type |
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
| MAL | Motion adaptation layer; the target contact-constrained animation layer |
| Foot lock | Anchoring the support foot and solving IK |
| Ground rebase | Embed-then-lift pose-space grounding |
| Inertialization | Transition that decays a pose offset and velocity difference |
| One-tick latch | Current schedule where the kernel reads the previous tick's `MotionReport` |
| Prediction / correction | Target schedule: predict the current report, then correct with the actual report |
| Absolute anchor slip | Distance between the current foot contact point and the contact point captured when support began; a distance, not a speed. Implemented in the demo per-leg force cut and dedicated slip probes; display grounding is a separate speed gate (see [Slip metric](../Architecture/SlipMetric.md)) |
| Slip ratio | Support-foot displacement or slip speed divided by body displacement or speed; a diagnostic, not the absolute slip |
| MotionQuery | Downward Coupling query: body state, trajectory, supports, environment |
| MotionReport | Upward Coupling report: foot phases, anchors, root delta, quality flags |
| MotionLedger | Coupling authority, residual, and event ledger |
| Blended / Coupled / Decoupled | Coupling authority modes |
| Root motion | Root displacement and yaw extracted from an animation clip |
| Distance curve | Authored displacement curve used for in-place clips |
| Contact phase | Per-foot support or swing state reported by the animation runtime |
| Support plane | Confirmed plane under a foot, with point, normal, and confidence |
| Borrowed stack | Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule primitives, and assets used to complete the demo but not claimed |
