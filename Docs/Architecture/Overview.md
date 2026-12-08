# System overview

CBL separates displacement, pose, and the contract between them. The kernel owns horizontal
body motion. The host owns geometry, clip pose, foot anchors, vertical height, and the visible
root. The pure-physics demo is a kernel-only loop: it uses the host grounding stage, not the
PCMF field or the coupling scheduler. The fused and animation layers use the PCMF and coupling
path and are experimental.

## Layers

| Layer | Owns | Code | Status |
|---|---|---|---|
| Kernel | Position, velocity, contact load, drive, brake, cone, collision, facing, energy | `Cbl/Core`, `Cbl/Math` | Supported |
| Coupling | Motion contract, directive slot, plan slot, prediction, correction, ledgers | `Cbl/Coupling` | Experimental |
| PCMF | Pose, phase, field blend, anchors, proposed directive | `Cbl/Animation/Pcmf` | Experimental |
| Host | Clip sampling, probes, grounding, terrain, render, input | `Demo/App`, `Demo/Kit`, `Demo/Animation`, `Demo/Asset` | Pure physics supported |
| Studio | Analysis, row authoring, bank bake, replay, export | `Tools` | Supported |

The kernel and the pure-physics host are the acceptance surface. The fused and animation layers
share the same binary, build, and start; they are not part of the acceptance suite.

## Data model

A drive row is keyed by `(animation, limb, contact index)`. It carries a signed whole-body
contact impulse, an onset, a sampled signed curve, and a minimum friction demand. The row is
data: the kernel has no clip name, bone name, or target speed.

| Source | Owner | Content |
|---|---|---|
| `LocomotionProfile.toml` | Movement designer | Per animation, limb, and contact index: `friction`, `onset`, `impulse`, `shape` |
| `ProjectConfig.toml` | Technical artist | Character, world, tuning, media, analysis, and the animation-to-limb binding |
| Drive bank | Host bake | Numeric ids, character limits, rows, media, external presets, and policy |

The Studio writes the two TOML files. The host bakes the bank, validates it once, and passes the
prevalidated bank to the kernel step. Stride, cadence, stance window, and loop entry speed are
measured from the clip at analysis time; they are not authored values.

## Pure-physics tick

```text
1  sample the selected clip at the loop phase and build the visible pose
2  ensure the clip analysis; update the primitive's measured speed and velocity
3  seed the entry velocity from the closed orbit after the first analysis
4  build the intent; advance the kernel body
   contact probes -> budget -> grounding -> drive step -> contact force
5  apply the root correction, update sole slip, and encode the pose
6  at display rate, blend the authored pose and targets, then re-solve both legs
```

The body position is the kernel's. The visible pelvis follows the kernel position plus the
accounted height and the pose correction. The clip's authored pelvis translation stays on the
skin; it does not move the body.

## Kernel step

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
10 cone          one resultant per plant; brake first, drive scaled
11 gravity       slope impulse with confirmed contact
12 integrate     sustained drive and support; tick-start brake and external impulse
13 slide         collide and slide
14 facing        accounted turn channel
15 write         quantized state, plants, ledgers, report
```

## Ownership rules

- Input writes no body state; it produces an `InputSnapshot` and a `MotionIntent`.
- The kernel is the only writer of horizontal position, horizontal velocity, contact state, and
  the energy ledger.
- The host owns the vertical channel, foot anchors, and the visible root. The kernel owns the
  horizontal channel that the anchor solve must follow.
- The pure-physics loop commits the body height that the grounding stage returns. The display
  root is render-only and cannot write canonical state.
- The coupling commits a directive; the animation only proposes one.
- The world impulse is the row vector rotated by facing, not the input direction.
- Speed is the integral of the delivered net impulse. No path holds a speed setpoint.

## Repository layout

| Path | Content |
|---|---|
| `Cbl` | Kernel, coupling contract, PCMF |
| `Demo` | Pure-physics showcase, assets, renderer, and reference host |
| `Tools` | CBL Parameter Studio |
| `Test` | Kernel, drive, contact, host, and acceptance tests |
| `Benchmarks` | Kernel, contact, host, and drive microbenchmarks |
| `Build` | CMake modules, batch entry points, and generated output |
| `Docs` | This documentation and the paper |

## Boundaries

- The body is upright and yaw-only. The kernel has no pitch, roll, or contact torque.
- Horizontal displacement is contact-impulse physical. Height, facing, collision slide, and the
  display root are accounted channels with explicit writers and budgets.
- Ballistic flight, jump, and landing are host-side height behavior in the pure-physics demo,
  not kernel forces.
- The fused and animation layers are experimental. Do not cite them as evidence for the
  supported contract.
