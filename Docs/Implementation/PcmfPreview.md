# PCMF showcase layers

The PCMF preview now drives three layers of the Demo. All of them run the motion
contract, the coupling scheduler, and a PCMF backend. Only the Demo body and the
pure-physics layer run the kernel host character.

| Mode | Body | Animation | Kernel |
|---|---|---|---|
| `fused` | kernel contact/force loop | blended PCMF field | yes |
| `physics` | kernel contact/force loop | one forced PCMF primitive, auto-played | yes |
| `animation` | host reference integrator | one primitive or blended field, auto-played | no |

`--mode pcmf` is an alias for `--mode animation`.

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
`-1` keeps normal blended evaluation. The HUD combo and `--primitive N` use it.
The auto-drive path reads the primitive's `GaitDirection`/`ContactRegime` from the
public field description, so selecting Idle, Walk_Fwd, Walk_Bwd, or a strafe
primitive moves in that primitive's direction. This is how the pure-physics layer
shows each reference animation separately.

## HUD and controls

The HUD shows tick/kind, body/kernel state, normal force, displacement, foot slip,
plan id/state/validity/lease, pattern tuple, phase bars, contact states, top-k
field weights, prediction validity, anchors, pose/display corrections, debt,
holes, and quality flags. The 3D view draws the PCMF skeleton, soles, supports,
anchors, contact normals, and force arrows.

| Input | Action |
|---|---|
| `W/A/S/D`, `Shift` | Fused body only |
| `T` or `terrain` combo | Flat/course |
| `primitive` combo | Force one primitive / blend |
| `F1` | HUD |
| `R` | Reset |
| `Ctrl+Q` | Quit |

## Commands

```cmd
CBLDemo --mode fused
CBLDemo --mode physics --headless --frames 90
CBLDemo --mode animation --headless --frames 90 --terrain course --trace
CBLDemo --mode fused --hidden --frames 120 --auto-drive --screenshot shot.png
CBLDemo --mode animation --help
```

## Tests

`Test/Demo/PcmlTest.cpp` covers reference and kernel body modes, forced primitive
selection, course terrain, plan causality, lease ticks, bounded correction/debt,
zero contact holes, stable anchors, visible-root composition, and determinism.
The demo registers `CBLPcmfFusedHeadlessSmoke`, `CBLPcmfPhysicsHeadlessSmoke`,
and `CBLPcmfAnimationHeadlessSmoke` in addition to the PCMF/PCML unit suites.
