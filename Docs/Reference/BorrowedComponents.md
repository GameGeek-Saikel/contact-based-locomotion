# Borrowed components

This page separates the project's contribution from the animation and controller stack borrowed to build a complete demo. The rule is simple: if CBL did not invent it, this page says so. The README, the paper, and review replies must not present a borrowed component as a contribution.

The owner estimates that borrowed animation and controller scaffolding accounts for roughly 80% of the demo. This page does not claim a line-count measurement; it records the boundary in engineering terms.

The borrowed animation stack is a reference baseline, not an approved final architecture. The independent review finds that it does not meet the five owner requirements (data efficiency, 100-character performance, force feedback, physics-authoritative trajectory, terrain response); the physics-coupled motion field is conditionally approved for a prototype. See [Animation system review](../Architecture/AnimationSystemReview.md).

## Borrowed motion and controller stack

| Component | Source and credit | What CBL uses | What CBL does not claim |
|---|---|---|---|
| Motion Matching | Simon Clavet, *Motion Matching and the Road to Next-Gen Animation*, GDC 2016; Daniel Holden's reference implementation; Epic's Pose Search documentation | Classic database, feature vector, trajectory query, AABB search, inertialized transitions | The algorithm, the feature design, or the production workflow |
| Learned Motion Matching | Holden, Kanoun, Perepichka, Popa, *Learned Motion Matching*, ACM TOG 39(4), 2020 | Related-work context; an optional future backend | The method; the demo does not run a learned network |
| Environment-aware Motion Matching | ACM TOG 2025, DOI 10.1145/3763334 | Footprint ellipse, obstacle penalty, and height-feature idea in the environment features | The paper's method or results |
| Long-horizon Motion Matching | IEEE Access 2023, DOI 10.1109/ACCESS.2023.3240589 | Future-horizon query idea | The recursive search method |
| Inertialization | David Bollo, *Inertialization: High-Performance Animation Transitions in Gears of War*, GDC 2018 | Transition offset and velocity decay | The technique |
| Foot lock and simulated bone | Daniel Holden, *Code vs Data-Driven Displacement* | World anchor, two-bone IK, release rules, offset decay | The technique |
| Ground rebase and snap-to-ground | Industry character-controller practice; the embed-then-lift pattern described in the research notes | Display root rebase and per-foot lift | The technique |
| Foot placement on stairs | Unreal Engine Foot Placement and published forum reports | Stair and slope reference cases and failure modes | The implementation |
| Motion warping and distance matching | Epic Games documentation; Lyra locomotion guidelines | Root-motion and distance-curve reconciliation in the ledger | The techniques |
| Character-controller primitives | Unity `CharacterController`, Unreal `CharacterMovementComponent` and Mover, Jolt `CharacterVirtual`, Rapier | Sweep, slope limit, step offset, snap-to-ground, capsule casing | The controller products or their APIs |
| Contact and impulse concepts | Standard rigid-body and robotics literature (sequential impulses, friction cones, projected gradient, complementarity) | Friction cone, normal load share, equilibrium QP, energy projection | Inventing the general primitives; the locomotion-specific formulation and implementation are CBL's |
| Animation assets | Quaternius Universal Animation Library, CC0 1.0 | UAL1 and UAL2 character and clips | The assets, their style, or their coverage |
| Runtime libraries | SDL3, glm, cgltf, stb, glad, Dear ImGui, GoogleTest, CNL, xxHash | Window, math, glTF, image, UI, tests, fixed-point, hashing | The libraries; see [Dependencies](Dependencies.md) |

The animation runtime in `Animation/` is a CBL implementation of these published techniques. It is not a vendored copy of a third-party engine. The research notes cite the sources; the demo integration and host adapters are CBL code. The distinction does not make the animation stack a contribution: the techniques and the production workflow are borrowed.

## What remains CBL's contribution

| Contribution | Location | Why it is claimed |
|---|---|---|
| Fully physical displacement kernel | `Cbl/Core/Physics`, `Cbl/Core/Contacts`, `Cbl/Core/Locomotion` | Canonical quantized state, authority arbitration, contact budget, friction cone, energy projection, support constraint, collide-and-slide, deterministic step |
| Designer-facing contact program | LDF schema and `Cbl/Core/Locomotion`, host per-leg overrides | A movement technique is data: pattern, turn curve, impulse profile, support policy, force site |
| Morphology-neutral coupling contract | `Cbl/Core/Coupling`, `Bridge/`, `Test/Morphology/HexapodTest.cpp` | Eight per-limb channels; a six-leg stance uses the same budget, solve, and latch |
| Three-layer boundary and ledger | `Cbl/Core/Coupling`, `Bridge/` | One writer per quantity; typed contract; residual accounting; replaceable animation layer |
| Prediction and correction design | [Latency](../Architecture/Latency.md) | Target design for removing the one-tick report staleness; not implemented |
| Motion adaptation design | [Motion adaptation](../Architecture/MotionAdaptation.md) | Target design for one contact-constrained solve; not implemented |
| Verification and probes | `Test/`, `Demo/App/AnimationLab/Lab/LabProbes*` | State hashes, replay, contact gates, terrain, morphology, and headless probes |
| Performance model | `Benchmarks/`, [Performance budget](PerformanceBudget.md) | Fixed per-tick budget with measured ranges |

## Claim rules

1. A paper or README sentence that describes Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule movement, root motion, or warping must cite the source and must not imply that CBL invented it.
2. A demo feature that exists only to make the integration playable is labeled "demo stack" or "borrowed" in its document.
3. The kernel's contribution is the displacement and contact model, not the visual quality of the borrowed animation.
4. The target designs (latency, motion adaptation) are labeled as targets until their acceptance probes pass.
5. When a borrowed component is removed or replaced, the kernel contract must still pass its tests. If it does not, the boundary is wrong.

## Review checklist

- Does the change add a claim about animation, IK, grounding, or controller behavior? Point to this page.
- Does the change attribute a published technique to CBL? Add the citation and the "borrowed" label.
- Does the change present a target design as implemented? Link the status table in [Positioning](../Architecture/Positioning.md).
- Does the change move a write across a layer boundary? Check the ownership table in [Overview](../Architecture/Overview.md).
