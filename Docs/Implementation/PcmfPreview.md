# PCMF showcase layers

The PCMF loop drives all three showcase layers. The animation layer is the
complete motion-field showcase: manual 8-way/strafe movement, top-k pose matching,
and field blending/transitions over the host reference body. See [Demo](Demo.md).

| Mode | Body | Animation | Kernel |
|---|---|---|---|
| `fused` | kernel contact/force loop | blended PCMF field + UAL avatar | yes |
| `physics` | kernel contact/force loop | one forced UAL animation + UAL avatar | yes |
| `animation` (`pcmf` alias) | host reference integrator | manual 8-way/strafe field, top-k pose matching, presets | no |

The UAL field is sampled from
UAL1 plus the UAL2 animation supplement; the adapter that samples it also owns the
skin retarget (`Demo/App/PcmfLab/UalPreview.*`), so the skin and the PCMF FK share
one pose. `--trace-align` reports the worst joint distance and `--align-limit`
turns it into a test gate.

## Minimal PCML loop

`Demo/App/PcmfLab/Pcml.*` is the host composition. Per fixed tick:

```text
BeginTick(N) -> tick kind, applied plan
kernel step or reference-body step for N
build motion query N (kernel support/contact evidence when kernel-owned)
Predict(query N)
PCMF.Evaluate(query N, pose N, report N)
Reconcile(predicted N*, actual N)
CommitPlan(report.PlanDraft, N) on a replan tick, else CarryLease(N)
apply the bounded pose correction to the root joint
one FK -> visible pose
```

The kernel path forwards PCMF foot probes into the host contact step and reads
the resulting canonical state, support table, contact budget, and foot slip. The
reference path integrates the body and synthesizes flat/course support. PCMF and
coupling never write either body.

## Primitive selection

`PcmfConfig::ForcedPrimitiveId` forces one field primitive at the current phase;
`-1` keeps normal blended evaluation. The HUD combo, the showcase panel, and
`--primitive N` use it. The auto-drive path reads the primitive's
`GaitDirection`/`ContactRegime`/`SpeedAnchor` from the public field description,
so selecting Idle, Walk_Fwd, Walk_Bwd, or a strafe primitive moves in that
primitive's authored direction and speed. This is how the pure-physics layer shows
each animation separately with live kernel force, displacement, and slip.

When no primitive is forced in the pure-animation layer, `AutoDrivePreset` runs
one of three blending scenarios: a Walk->Jog speed ramp, a forward/left/back/right
direction sweep, or turn in place. The active primitive's authoring clip selects a
`MotionForceConfig.toml` row; its force, windup, follow-through, direction and brake
values feed the kernel body and its slip limit is the HUD/log budget. See
[Demo](Demo.md#force-config).

## HUD and controls

The HUD shows tick/kind, body/kernel state, normal force, displacement, foot slip,
plan id/state/validity/lease, pattern tuple, phase bars, contact states, top-k
field weights, prediction validity, anchors, pose/display corrections, debt,
holes, and quality flags. The 3D view draws the PCMF skeleton, soles, supports,
anchors, contact normals, and force arrows.

| Input | Action |
|---|---|
| `W/A/S/D`, `Shift` | Fused body only |
| `T` or `terrain` combo | flat / course / slope / stairs (flat/slope/stairs are infinite) |
| `animation` combo | Force one animation / blend |
| `movement preset` combo (animation) | Walk->Jog blend, direction sweep, turn in place, forced animation |
| `F1` | HUD |
| `R` | Reset |
| `Ctrl+Q` | Quit |

## Commands

```cmd
CBLDemo --mode fused
CBLDemo --mode physics --headless --frames 90 --terrain stairs
CBLDemo --mode pcmf --headless --frames 90 --terrain course --preset 2 --trace
CBLDemo --mode fused --hidden --frames 120 --auto-drive --screenshot shot.png
CBLDemo --mode pcmf --headless --frames 120 --align-limit 0.05
CBLDemo --mode pcmf --help
```

## Tests

`Test/Demo/PcmlTest.cpp` covers reference and kernel body modes, forced primitive
selection, course terrain, plan causality, lease ticks, bounded correction/debt,
zero contact holes, stable anchors, visible-root composition, and determinism.
The demo registers `CBLPcmfFusedHeadlessSmoke`, `CBLUalPhysicsHeadlessSmoke`,
and `CBLPcmfAnimationHeadlessSmoke` in addition to the PCMF/PCML unit suites.
