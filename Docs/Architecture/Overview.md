# Architecture overview

CBL separates displacement, pose, and the contract between them. The kernel owns horizontal
body motion; the host owns geometry, pose, and the visible root; the coupling owns the
directive slot between a pose proposal and the kernel.

## Layers

| Layer | Owns | Code | Status |
|---|---|---|---|
| Kernel | Position, velocity, contact load, drive, brake, cone, collision, facing, energy | `Cbl/Core`, `Cbl/Math` | Supported |
| Coupling | Motion contract, directive slot, plan slot, prediction, correction, ledgers | `Cbl/Coupling` | Used by the PCMF and the showcase |
| PCMF | Pose, phase, field blend, anchors, proposed directive | `Cbl/Animation/Pcmf` | Used by the fused and animation layers |
| Host | Clip sampling, probes, grounding, terrain, render, input | `Demo/App`, `Demo/Kit`, `Demo/Animation` | Pure physics is supported |
| Studio | Analysis, row authoring, bank bake, replay, export | `Tools` | Supported |

The pure-physics showcase is the only demo surface with an acceptance suite. The fused and
animation layers build and start, but they are experimental: their probes are not part of the
supported contract and are not advertised as passing.

## One data model

A drive row is keyed by `(animation, part, contact index)`. It carries the forward lobe of a
signed whole-body contact impulse, an onset, a sampled signed curve, and a minimum friction
demand. The row is data; the kernel has no clip name, bone name, or target speed.

| Source | Owner | Content |
|---|---|---|
| `LocomotionProfile.toml` | Movement designer | Per animation, limb, and contact index: `friction`, `onset`, `impulse`, `shape` |
| `ProjectConfig.toml` | Technical artist | Character, world, analysis, medium, binding |
| `Binding.toml` | Bake input | Animation identity, part-to-limb map, contact indices |
| `ProjectTuning.toml` | Technical director | Tick rate, gravity, medium, policy |

Stride, cadence, stance window, and loop entry speed are measured by the clip analysis at bake
time. They are not authored values.

## The pure-physics tick

```text
frame
  1  host samples the selected UAL clip at the current phase
  2  host analyzes the clip once, then caches its contact windows and motion
  3  host builds the intent and advances the kernel body
  4  kernel updates contact load, plants, brake, cone, gravity, and fixed state
  5  host grounds the feet, solves the legs, and writes the visible pose
  6  host applies the display root and renders
```

Inside the kernel step (step 3 to 4):

```text
1  input          windowed samples -> InputSnapshot
2  intent         unit direction, magnitude, movement presence, turn request
3  directive      the committed DriveDirective for this tick
4  contact        host probe evidence -> contact budget and per-limb load
5  resolve        active rows -> one ResolvedRow per limb
6  plants         open, advance, enable, close; sample onset, net impulse, curve
7  brake          transition brake, distributed by load
8  support        strength-limited up-slope force
9  demand         signed curve share per plant
10  cone          one resultant per plant; brake first, drive scaled
11  gravity       slope impulse with confirmed contact
12  integrate     v += (J_brake + J_support + J_drive + J_gravity) / m
13  slide         collide and slide
14  facing        accounted turn channel
15  write         quantized state, plants, ledgers, report
```

## Ownership rules

- Input writes no body state; it produces an `InputSnapshot` and a `MotionIntent`.
- The kernel is the only writer of horizontal position, horizontal velocity, contact state,
  and the energy ledger.
- The host owns the vertical channel, foot anchors, and the visible root. The kernel owns the
  horizontal channel that the anchor solve must follow.
- The coupling commits a directive; the animation only proposes one.
- The drive direction is the row's impulse vector rotated by facing, not the input direction.
- Speed is the integral of the delivered net impulse. No path holds a speed setpoint.

## Repository layout

| Path | Content |
|---|---|
| `Cbl` | Kernel, coupling contract, PCMF |
| `Demo` | Supported pure-physics showcase, animation helpers, assets, and reference host |
| `Tools` | CBL Parameter Studio |
| `Test` | Kernel, drive, contact, host, and acceptance tests |
| `Benchmarks` | Kernel, contact, host, and drive microbenchmarks |
| `Build` | CMake modules, batch entry points, and generated output |
| `Docs` | This documentation and the paper |

## Current boundaries

- The body is upright and yaw-only. The kernel has no pitch, roll, or contact torque.
- Horizontal displacement is contact-impulse physical. Height, facing, collision slide, and
  the display root are accounted channels with explicit writers and budgets.
- Ballistic flight, jump, and landing are host-side height behavior in the pure-physics
  demo, not kernel forces.
- The fused and animation layers are not acceptance-tested. Do not cite them as evidence.