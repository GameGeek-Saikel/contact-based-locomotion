# Borrowed components

What the demo borrows from published animation and controller work, and what CBL never claims.

**Borrowed reference.** The borrowed stack is a comparison baseline. It is not evidence for the kernel
or the drive model.

## The rule

If CBL did not invent it, this page says so. Any paper, README, or review sentence that describes a
borrowed component cites the source and does not imply that the project invented it.

## Borrowed for the demo

| Component | Source and credit | Used for | Not claimed |
|---|---|---|---|
| Motion Matching | Simon Clavet, *Motion Matching and the Road to Next-Gen Animation*, GDC 2016; Daniel Holden's reference implementation; Epic Pose Search | Database, feature vector, trajectory query, transition selection | The algorithm, the feature design, the production workflow |
| Inertialization | David Bollo, *Inertialization: High-Performance Animation Transitions in Gears of War*, GDC 2018 | Transition offset and velocity decay | The technique |
| Foot IK and foot lock | Daniel Holden, *Code vs Data-Driven Displacement*; Unreal foot placement | World anchor, two-bone IK, release rule, offset decay, stair placement | The technique |
| Ground rebase | Industry character-controller practice; the embed-then-lift pattern in the research notes | Display root rebase and a per-foot lift | The technique |
| Capsule primitives | Unity `CharacterController`, Unreal `CharacterMovementComponent` and Mover, Jolt `CharacterVirtual`, Rapier | Sweep, slope limit, step offset, snap-to-ground, capsule casing | The controller products and their APIs |
| Assets | Quaternius Universal Animation Library, CC0 1.0 | Character model and clips | The assets, their style, and their coverage |
| Runtime libraries | SDL3, glm, cgltf, stb, glad, Dear ImGui, GoogleTest | Window, math, glTF, image, UI, tests | The libraries; see [Dependencies](Dependencies.md) |

The reference pipeline runs Motion Matching, foot lock, and display grounding to keep the fused demo
playable. It sits outside target authority, replay, and acceptance, and acceptance runs with root motion
and display grounding disabled. The PCMF is the target animation layer: it selects from a compact field
rather than a clip database.

## What CBL claims

The kernel's horizontal and contact displacement, the drive model that replaces the host-side velocity
path, the coupling contract and its ledger, the accounted height, facing, collision, and display
channels, and the gates that verify them. Visual quality is not part of the claim.

## Why the kernel and the contract must build without them

- `CBLKernel` links only `CBL::Cnl` and `CBL::XxHash`. `CBLCoupling` links the kernel. The animation
  layer is a separate target, so `-DCBL_BUILD_PCMF=OFF` builds the kernel and the coupling contract
  without it.
- `KernelConstraints` rejects `glm`, `<iostream>`, non-standard extensions, and forbidden math under
  `Cbl/`. The animation folder is excluded because it is floating point and uses trigonometry by design;
  it is never linked into the kernel.
- The contract is POD and fixed-capacity. `MotionQuery` and `MotionReport` are standard-layout types
  with no exceptions, RTTI, allocation, or pose handle, so no animation type crosses the boundary. See
  [Motion contract](../Architecture/Contract.md).
- The null-backend check is the causal one: with no pose backend, the kernel gains no speed without a
  contact, and the PCMF writes no body state.
- A six-leg stance uses the same budget and solve with no animation at all
  (`Test/Morphology/HexapodTest.cpp`).

If removing a borrowed component breaks the kernel or the coupling contract, the layer boundary is
wrong.

## Claim rules

1. Cite the source for Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule
   primitives, root motion, or warping, and label the component as borrowed.
2. Label a demo-only feature as demo stack, and keep it out of the architecture claim.
3. Present the kernel's contribution as the displacement and contact model, not as animation quality.
4. Keep the kernel and coupling tests green when a borrowed component is removed or replaced.
