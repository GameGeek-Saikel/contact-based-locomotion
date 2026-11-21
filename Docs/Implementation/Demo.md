# Demo

`CBLDemo` is one 3D executable (SDL3 + OpenGL 3.3) with three showcase layers.
All three layers run the same fixed PCML tick and retarget the same real UAL
character; they differ in who owns displacement and which animation selection the
field uses.

| Layer | Command | Body owner | Animation source |
|---|---|---|---|
| Demo body (default) | `CBLDemo --mode fused` | Kernel contact/force loop | Blended PCMF field sampled from UAL clips |
| Pure physics | `CBLDemo --mode physics` | Kernel contact/force loop | One forced UAL animation, auto-played |
| Pure animation | `CBLDemo --mode animation` | Host reference integrator | Blended PCMF field or one forced animation, movement presets |

The borrowed Motion Matching stack remains available as reference material, not
as the target architecture:

| Reference mode | Command |
|---|---|
| Motion Matching + kernel | `CBLDemo --mode reference` |
| Motion Matching, no kernel | `CBLDemo --mode reference-animation` |
| Capsule-only physics | `CBLDemo --mode capsule [--headless]` |

`--mode pcmf` is an alias for `--mode animation`. The old AnimationLab clip
showcase is not a layer; it remains inside the reference modes.

## UAL retarget

`Demo/App/PcmfLab/UalPreview.*` samples UAL clips into PCMF primitives, builds the
PCMF skeleton from the UAL skin hierarchy, and drives the UAL skin from the solved
PCMF pose. Every joint frame is the joint's bind **world** frame, so bind local
rotations are identity, bone offsets point down for legs and forward for feet, and
the limb lengths are Euclidean. The UAL root bone is folded into the pelvis, which
is the PCMF body root. Local transforms convert with

```text
q_pcmf = F * A_parent * q_ual * A_joint^-1 * F^-1
```

where `A` is the kernel-frame bind world rotation and `F` is the 180 degree yaw
that turns the UAL facing into the kernel facing. The same transform is inverted
when the solved pose is written back to the UAL skeleton, so the visible skin, the
debug skeleton, and the contact sole points describe one pose. `--trace-align`
prints the worst joint distance and `--align-limit M` fails a headless run when it
exceeds `M` metres.

The field is sampled from UAL1 plus the UAL2 animation supplement. UAL2 provides
the authored `Walk_Fwd/Bwd/L/R` family that UAL1 does not contain. The primitive
set is Idle, Walk forward/back/left/right, Jog forward/back/left/right, two Jog
diagonal variants, and Turn.

## Layer 1: Demo body

The fused layer runs the kernel host backend, builds a motion query from the
kernel state and contact support, evaluates the blended PCMF field, and applies
the coupling correction to the visible pose. The kernel owns position, velocity,
support, and contact forces; PCMF owns pose, phase, anchors, and the plan draft.
The coupling layer is the only plan writer. The rendered avatar is the real UAL
model; the debug skeleton is the same retargeted pose used by the solver and HUD.

`T` or the `terrain` combo switches `flat`, `course`, `endless slope`, and
`stairs`. The HUD shows body state, kernel force, displacement, foot load, foot
slip, plan/lease, phase, field weights, prediction debt/holes, and quality flags.

## Layer 2: Pure physics showcase

`--mode physics` runs the same kernel body but forces **one animation at a time**.
The selected primitive's authored direction and speed drive the input:
Idle stays in place, Walk_Fwd moves forward, Walk_Bwd backward, the L/R clips
strafe, and the Jog clips run. The PCMF solver still plays the selected animation
and reports pose/phase; the kernel owns contacts and displacement.

The `Pure physics showcase` window selects the animation by name, the terrain, and
shows live data from the kernel: total normal force, per-foot load, displacement
from reset, body speed, support contacts, and per-foot absolute slip. `--primitive
N` sets the startup animation and `--terrain NAME` the startup terrain.

## Layer 3: Pure animation showcase

`--mode animation` uses the host reference body, not the kernel. It demonstrates
animation blending and the PCMF movement response without contact forces:

| Movement preset | Behaviour |
|---|---|
| Walk -> Jog speed blend | A target-speed ramp moves the field weight from the Walk family to the Jog family |
| Direction sweep | Forward -> left -> back -> right, blending the authored direction clips |
| Turn in place | Yaw input keeps the body planted and blends the turn family |
| Forced animation | One selected animation at its authored speed |

The `Pure animation showcase` window selects the preset, the animation, and the
terrain, and lists the active top-k animation weights with their names. The
visible avatar is again the real UAL model; the PCMF state is the debug skeleton.
`terrain` switches both the synthetic reference ground and the rendered scene. The
kernel force rows are absent by design.

## Kernel boundary

The kernel library contains generic physics, contacts, the motion contract, and
the scheduler. Concrete biped data and host adapters are not in `Cbl/`:

- `Demo/Reference/Pcmf/` owns the 18-joint reference skeleton and the procedural
  biped field. The PCMF backend accepts a caller-built field; `MakeBindPose` and
  the solve carry no host body height.
- `Demo/Reference/Host/` owns the reference geometry and demo host character.
- `Demo/Reference/Animation/` and `Demo/Reference/Bridge/` are the borrowed
  Motion Matching reference stack.
- `Demo/App/PcmfLab/` owns the UAL sampling, the retarget, the PCML loop, and the
  showcase UI.

`Cbl/Animation/Pcmf` evaluates a supplied field; it does not build a humanoid
matrix.

## Stack budget

The Windows default stack reserve is 1 MB. `Pcmf::Field` is about 0.6 MB and `UalPreview` embeds one; keep both off the stack. `UalPreview`, the field built by `PcmlLoop::Initialize`, and the reference primitive array are heap-allocated for this reason. A stack overflow aborts before the first frame and surfaces as exit code `0xC00000FD` (`-1073741571`).

## Run and tests

```bat
Build\cbl.bat -Task run
Build\cbl.bat -Task run -Mode fused --headless --frames 90 --terrain course
Build\cbl.bat -Task run -Mode physics --headless --frames 90 --terrain stairs
Build\cbl.bat -Task run -Mode animation --headless --frames 90 --terrain flat --preset 1
Build\cbl.bat -Task run -Mode animation --headless --frames 120 --align-limit 0.05

rem The launcher adds the layer shortcuts and the smoke suite:
Build\run-demo.bat -Mode physics -Terrain stairs
Build\run-demo.bat -Mode animation --preset 1
Build\run-demo.bat -Check
```

`ctest` registers one headless smoke entry per layer, per-animation and
per-terrain physics entries, the two animation blend presets, and a retarget
alignment gate. `Test/Demo/PcmlTest.cpp` covers reference and kernel body modes,
forced primitive selection, terrain switching, plan lifecycle, debt/holes,
anchors, and determinism.

## Run logs

Every showcase run writes a timestamped session next to the build tree
(`<exe>/../../logs`, which is `Build/out/logs` for the dev preset). Override the
root with `--log-dir PATH` or `CBL_DEMO_LOG_DIR`. Each session directory contains:

| File | Content |
|---|---|
| `demo.log` | Session header, mode/config, info/warning/error lines, per-tick animation/physics data, final summary |
| `input.log` | Raw SDL key/mouse/window events and a per-tick input snapshot |
| `ticks.csv` | One structured row per tick (body, force, contacts, slip, phase, quality, health) |

Levels are `debug`, `info`, `warn`, and `error`; `--log-level` filters messages,
`--no-log` disables the session. Warnings cover PCMF quality flags, UAL/PCMF
alignment above 0.10 m, foot slip above 0.30 m, and body height outside
0.20–2.50 m. Errors cover initialization, tick, capture, and alignment-limit
failures. The end of the run prints `DEMO_LOG directory=... result=PASS|WARN|FAIL`.
`--log-selftest` reopens the three files, checks the session and summary markers,
the CSV rows, the input records, and the error count, then prints
`DEMO_LOG_SELFTEST PASS|FAIL`; CI registers it as `CBLDemoLogSelfTest`.

## Force config

`Demo/Assets/Config/MotionForceConfig.toml` is loaded by the three showcase layers at
startup. `--force-config PATH` selects another file and `--no-force-config` disables it.
The active animation is the forced primitive in the pure-physics layer, or the
top-weight primitive in the fused/animation layers; its authoring `SourceClip` selects
the matching `[clips."..."]` section. When several top-k clips have entries, the values
are weight-averaged, so symmetric `Walk_L`/`Walk_R` blends cancel their direction
offsets instead of flipping every tick.

| Key | Mapping in the simplified host body |
|---|---|
| `force_n` | Upper bound for the body drive impulse (`Σ per-leg force × dt`) |
| `windup_s` | Drive ramp from the start of a movement episode |
| `follow_through_s` | Coast hold after the drive target drops to zero |
| `direction_deg` | Drive direction offset (mean of the two legs; one body impulse) |
| `brake_coefficient` | Deceleration scale relative to the 0.70 default |
| `slip_limit_m` | Slip budget shown in the HUD and logged once when the active clip exceeds it |

A missing section keeps the implementation defaults. A malformed default file logs a
warning and continues; a malformed explicit `--force-config` file fails the run. The
loading path and active per-clip values appear in the HUD/panel and in the
`[config]`/`[force]` log lines; `force-config:` is printed on stdout. The reference
AnimationLab uses the same parser through `Demo/Kit/Config/MotionForceConfig.*` and its
own per-leg tuning table. The simple host body has no per-clip kernel slip limit, so
`slip_limit_m` is a display/warning budget rather than a kernel constraint.

## Controls

| Input | Action |
|---|---|
| `W/A/S/D`, `Shift` | Fused body input |
| Left/right drag, wheel | Orbit/zoom |
| `T` or `terrain` combo | flat / course / endless slope / stairs |
| `animation` combo | One animation or the blended field |
| `movement preset` combo (animation) | Blending scenario |
| `F1` | HUD |
| `R` | Reset |
| `Ctrl+Q` | Quit |

The physics and animation layers auto-play their selected movement. The fused
layer accepts input; `--auto-drive` makes the reference/animation layer use its
preset.

## Visual evidence

The before captures are the previous `dev` revision (`5787f17`) with the earlier
retarget; the after captures are this rewrite at 1280x720 with the same layer,
assets, and tick.

| Scenario | Before | After |
|---|---|---|
| Demo body | ![before](../Assets/demo-fused-before.png) | ![after](../Assets/demo-fused-after.png) |
| Pure physics | ![before](../Assets/demo-physics-before.png) | ![after](../Assets/demo-physics-after.png) |
| Pure animation | ![before](../Assets/demo-animation-before.png) | ![after](../Assets/demo-animation-after.png) |
