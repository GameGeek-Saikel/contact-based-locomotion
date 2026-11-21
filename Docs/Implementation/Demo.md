# Demo

`CBLDemo` is one 3D executable (SDL3 + OpenGL 3.3) with three showcase layers.
All layers share the host kit, assets, and the same fixed tick; they differ only in
who owns displacement.

| Layer | Command | Body owner | Animation source |
|---|---|---|---|
| Demo body (default) | `CBLDemo --mode fused` | Kernel contact/force loop | Full PCMF field |
| Pure physics | `CBLDemo --mode physics` | Kernel contact/force loop | One UAL animation clip, auto-played |
| Pure animation | `CBLDemo --mode animation` | Host reference integrator | One PCMF primitive or the blended field |

The borrowed Motion Matching stack remains available as reference material, not
as the target architecture:

| Reference mode | Command |
|---|---|
| Motion Matching + kernel | `CBLDemo --mode reference` |
| Motion Matching, no kernel | `CBLDemo --mode reference-animation` |
| Capsule-only physics | `CBLDemo --mode capsule [--headless]` |

`--mode pcmf` is an alias for `--mode animation`. The old AnimationLab commands
moved to the reference modes.

## Layer 1: Demo body

The fused layer runs the kernel host backend, builds a motion query from the
kernel state and contact support, evaluates PCMF, and applies the coupling
correction to the visible pose. The rendered avatar is the real UAL model driven
by UAL Idle/Walk/Run clips at the PCMF body speed; the cyan debug skeleton shows
the PCMF pose used by the solver/HUD. The kernel owns position, velocity, support, and
contact forces; PCMF owns pose, phase, anchors, and the plan draft. The coupling
layer is the only plan writer.

Test terrain is selectable at runtime with the `terrain` combo or `T`:
`flat` and `course` (stairs and a ramp). The HUD shows body state, kernel force,
displacement, foot load, foot slip, plan/lease, phase, field weights, prediction
debt/holes, and quality flags.

## Layer 2: Pure physics showcase

`--mode physics` loads the real UAL model and animation assets (UAL1 plus the
supplement), then forces one UAL clip at a time. The selected clip's authored
direction drives the input: Idle stays in place, Walk_Fwd moves forward, Walk_Bwd
backward, and the L/R clips strafe. The kernel still owns displacement and
contacts, so the HUD and the `UAL clip showcase` window report real kernel normal
force, support feet, per-foot load, displacement, and foot slip while the clip
plays. The `clip` combo switches every loaded UAL clip; `terrain` switches
flat/full/course at runtime.

## Layer 3: Pure animation showcase

`--mode animation` uses the host reference body, not the kernel. It auto-plays
the selected PCMF primitive (or the blended field), so the preview shows phase,
weights, pose, anchors, and plan behavior without contact forces. The visible
avatar is again the real UAL model/animations; the PCMF state is drawn as the debug
skeleton. `terrain`
switches the synthetic support preset and the rendered scene. The HUD is the same
PCMF diagnostic panel; kernel force rows are absent by design.

## Kernel boundary

The kernel library contains generic physics, contacts, the motion contract, and
the scheduler. Concrete biped data and host adapters are not in `Cbl/`:

- `Demo/Reference/Pcmf/` owns the 18-joint reference skeleton and the procedural
  biped field (`MakeReferenceSkeleton`, `BuildReferenceField`). The PCMF backend
  accepts a caller-built field.
- `Demo/Reference/Host/` owns the reference geometry and demo host character.
- `Demo/Reference/Animation/` and `Demo/Reference/Bridge/` are the borrowed
  Motion Matching reference stack.

`Cbl/Animation/Pcmf` evaluates a supplied field; it does not build a humanoid
matrix.

## Run and tests

```bat
Build\cbl.bat -Task run
Build\cbl.bat -Task run -Mode fused --headless --frames 90 --terrain course
Build\cbl.bat -Task run -Mode physics --headless --frames 90
Build\cbl.bat -Task run -Mode animation --headless --frames 90 --terrain course
```

`ctest` registers one headless smoke entry per layer plus the PCMF/PCML unit
suites. `Test/Demo/PcmlTest.cpp` covers reference and kernel body modes, forced
primitive selection, terrain switching, plan lifecycle, debt/holes, anchors, and
determinism.

## Visual evidence

The reference demo before this rewrite (borrowed Motion Matching) and the three
showcase layers after it:

| Revision | Capture |
|---|---|
| Before (`dev`, reference) | ![Reference fused demo](../Assets/debug-view.png) |
| After, Demo body (real UAL avatar) | ![Fused showcase](../Assets/showcase-fused.png) |
| Before, physics layer (procedural PCMF) | ![Physics before](../Assets/showcase-physics-before.png) |
| After, physics layer (real UAL clip) | ![UAL physics showcase](../Assets/showcase-physics.png) |
| After, Motion Matching reference (real UAL) | ![UAL reference](../Assets/showcase-reference-ual.png) |
| After, pure animation (real UAL avatar) | ![Animation showcase](../Assets/showcase-animation.png) |

The before image for the pure-animation HUD is
[`showcase-animation-before.png`](../Assets/showcase-animation-before.png); it is
the prior PCMF preview at the same 1280x720 flat/auto-drive scenario.

## Controls

| Input | Action |
|---|---|
| `W/A/S/D`, `Shift` | Fused body input |
| Left/right drag, wheel | Orbit/zoom |
| `T` or `terrain` combo | Flat/course |
| `clip` combo (physics) | Any loaded UAL animation |
| `primitive` combo (fused/animation) | Forced PCMF primitive or blended field |
| `F1` | HUD |
| `R` | Reset |
| `Ctrl+Q` | Quit |

The physics and animation layers auto-play; fused accepts input unless
`--auto-drive` is set.
