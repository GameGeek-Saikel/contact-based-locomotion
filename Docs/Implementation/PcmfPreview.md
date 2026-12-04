# PCMF preview

The PCMF-only preview: one body, one motion field, and no kernel, with a fixed panel that shows what the field produced for the tick.

The preview runs the PCMF with a field sampled from the UAL clips. The reference body it advances is a host integrator, not the drive channel, so the preview shows the field and the pose, not a drive measurement.

## What it shows

`--mode animation` runs the [PCMF layer](PcmfLayer.md) against a reference body and draws host-side debug geometry only: the FK skeleton, the soles, the support planes, the contact points, the anchors, the support normals, and the force and aim arrows. The renderer converts the kernel frame to the demo frame at the drawing boundary, so no simulated value uses the demo frame.

The visible character and the skeleton are the same pose: the adapter retargets the UAL hierarchy into the PCMF skeleton and applies the solved pose back to the skinned model. `--trace-align` reports the worst joint distance and `--align-limit` turns it into a test gate. `--mode pcmf` is an internal alias for the same loop, kept for the focused tests.

## Fixed panel

The window is titled `Pure animation showcase`, opens at a fixed first-use position and 360 px width, and is the only debug window in this mode; `F1` hides it and a screenshot capture draws it regardless. A fixed layout keeps a capture comparable with the fused and physics panels.

| Row | Content |
|---|---|
| Terrain | `flat`, `slope`, or `stairs` |
| Field and mode | `PCMF motion field (top-k pose match)`; `manual` or `auto-drive preset` |
| Input | Forward and right wish, turn wish, and the strafe side |
| Animation | `blended field`, or the forced primitive by name |
| Phase | Body phase and both limb phases |
| Speed and pattern | Body speed, contact regime, gait direction |
| Pose matching | The active weights: primitive, weight, distance |
| Transition | `steady`, or the pattern change that started a blend |
| Epoch and tick | Pattern phase epoch and the tick index |
| Status | `running`, or `FAILED` with the first error |

## Manual input

| Input | Action |
|---|---|
| `W` / `S` | Forward, back |
| `A` / `D` | Strafe left, right |
| Left / Right arrow | Turn |
| `Shift` | Run tier |
| `T` | Cycle terrain: flat, slope, stairs |
| `F1` | Toggle the panel |
| `R` | Reset body, field state, and loop |
| `Ctrl+Q` | Quit |

The wish is the pair (forward, right), each in `[-1, 1]`, so a diagonal is two keys and the pair gives the eight-way grid; the strafe row reports which side is active. Turning is a separate axis. Manual input is the default here: the body follows the wish and the field follows the body.

`--auto-drive` replaces the keys with a scripted wish, and `--preset N` selects it and implies `--auto-drive`: `0` a forced animation or forward run, `1` a walk-to-run blend, `2` a four-direction sweep, and `3` a turn in place.

## Top-k pose matching

The query becomes one control point of 9 normalized dimensions. The field measures a diagonal-metric distance to every primitive anchor, keeps the top 4 for the UAL field, and blends pose keys with a temperature-scaled softmax. The panel lists the weights in order with each distance, so a wrong blend is visible before it becomes a wrong pose.

A forced primitive replaces the weight vector with one primitive at the current phase and leaves the pattern, the plan, and the solve untouched; `--primitive N` and the `animation` combo use it.

## The loop

`Demo/App/PcmfLab/Pcml.*` is the host composition: begin the tick and resolve the directive, step the reference body once, build and validate the query, predict, evaluate the PCMF, reconcile against the actual report, commit a proposed directive on a replan tick or carry the lease, apply the bounded pose correction to the root joint, and evaluate one FK. The body advances in one place; the PCMF and the coupling layer never write it.

```cmd
CBLDemo --mode animation
CBLDemo --mode animation --headless --frames 180 --preset 2 --trace
```

## Tests

The demo registers headless entries for this preview: a field smoke run, the blend preset, the direction sweep, and the retarget alignment gate. `Test/Demo/PcmlTest.cpp` covers the reference and kernel body modes, forced primitives, directive causality and lease ticks, the bounded correction, contact holes, stable anchors, and determinism.

## Limits

- The field and the skeleton are a humanoid with two limbs; more limbs are outside this preview.
- The reference body exists to give the field a query. It is not the kernel and produces no drive measurement.
- The clips are in-place UAL loops; stair, slope, and stop coverage comes from the pattern and the solve, not from authored motion.

## Related documents

- [PCMF layer](PcmfLayer.md): what the layer reads and writes.
- [Demo](Demo.md): the other layers, controls, and options.
- [Demo architecture](DemoArchitecture.md): the shared host composition.
