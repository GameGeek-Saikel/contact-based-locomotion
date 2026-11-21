# PCMF animation preview

`CBLDemo --mode pcmf` is a pure-animation preview. It runs the motion contract,
the coupling scheduler, and the PCMF backend without starting a kernel character.
A reference body integrator supplies the body transform; PCMF and coupling never
write it.

The preview exists to observe PCMF behavior in real time: field weights, discrete
pattern, body/limb phase, contact state, plan slot and lease, prediction validity,
anchor error, pose correction, prediction debt, and quality flags.

## Minimal PCML loop

`Demo/App/PcmfLab/Pcml.*` is the minimal physics-coupled motion loop (PCML), a host
composition, not a fourth layer. Per fixed tick:

```text
BeginTick(N) -> tick kind, applied plan
host body step N
build motion query N
Predict(query N)
PCMF.Evaluate(query N, pose N, report N)
Reconcile(predicted N*, actual N)
CommitPlan(report.PlanDraft, N) on a replan tick, else CarryLease(N)
apply the bounded pose correction to the root joint
one FK -> display pose
```

The body integrator reads intent; the PCMF reads the resulting query. Input-off
leaves the body at rest, and a PCMF pose change cannot move the body.

## HUD and controls

The HUD reads live query, report, ledger, and PCMF observability. It shows the tick
kind, applied/proposed plan id with validity/lease, pattern tuple, phase bars,
contact states, top-k field weights, speed, per-limb normal force, prediction flags,
anchor errors, pose root offset, display residual, debt, holes, and quality flags. The 3D view draws the PCMF skeleton,
joints, sole points, support points, anchors, contact normals, and force arrows.

| Input | Action |
|---|---|
| `W/A/S/D` | Move wish |
| `Shift` | Run |
| Left/right drag | Orbit camera |
| Wheel | Zoom |
| `F1` | Toggle HUD |
| `R` | Reset the loop |
| `Ctrl+Q` | Quit |

## Commands

```cmd
CBLDemo --mode pcmf
CBLDemo --mode pcmf --headless --frames 240 --trace
CBLDemo --mode pcmf --hidden --frames 90 --auto-drive --screenshot Docs/Assets/pcmf-preview.png
CBLDemo --mode pcmf --help
```

`--headless` prints a deterministic summary. `--screenshot` requires a visual run;
`--hidden` creates an invisible window for capture. `--auto-drive` feeds a
deterministic walk/run/turn script for visual runs, so a screenshot shows PCMF in
motion. `--fixed-dt` sets the fixed tick step.

## Tests

`Test/Demo/PcmlTest.cpp` checks initialization, body motion, PCMF non-ownership of
the body, plan causality (tick N executes only the plan committed at N-1), lease
ticks with no draft, bounded correction and debt, zero contact holes on a steady
walk, stable anchors (no slip releases), visible-root composition, and determinism.
Teleport/reset behavior is covered at the PCMF level in `Test/Pcmf/PcmfTests.cpp`.

## Evidence

The committed after image is reproducible with the command above (tick 90 walk,
1280x720, flat scene). The before image is a capture of the pre-change animation
preview at `dev` revision `7c9c7b1`:

```cmd
CBLDemo --mode animation --scene flat --frames 60 --screenshot Docs/Assets/pcmf-preview-before.png
```

The after mode is diagnostic: it draws the procedural PCMF skeleton and live HUD
rather than the UAL character used by the fused reference demo.
