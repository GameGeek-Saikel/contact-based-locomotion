# Glossary

Terms and abbreviations used in this repository.

| Term | Meaning |
|---|---|
| CBL | Contact-Based Locomotion; the project name |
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
| Foot lock | Anchoring the support foot and solving IK |
| Ground rebase | Embed-then-lift pose-space grounding |
| Inertialization | Transition that decays a pose offset and velocity difference |
| MotionQuery | Downward Coupling query: body state, trajectory, supports, environment |
| MotionReport | Upward Coupling report: foot phases, anchors, root delta, quality flags |
| MotionLedger | Coupling authority, residual, and event ledger |
| Blended / Coupled / Decoupled | Coupling authority modes |
| Root motion | Root displacement and yaw extracted from an animation clip |
| Distance curve | Authored displacement curve used for in-place clips |
| Contact phase | Per-foot support or swing state reported by the animation runtime |
| Support plane | Confirmed plane under a foot, with point, normal, and confidence |
