# Demo

`CBLDemo` is the single 3D demo executable (SDL3 + OpenGL 3.3). The default mode is
the fused demo: the animation lab, Motion Matching runtime, and the CBL kernel
displacement layer run in one loop. The animation and physics labs are subsets of
the same executable, selected with `--mode`.

The fused demo is the integration reference for the kernel. Its Motion Matching, foot-lock, and grounding stack is a borrowed comparison backend to make the kernel playable; the target animation architecture is the physics-coupled motion field in [Motion adaptation](../Architecture/MotionAdaptation.md). See [Borrowed components](../Reference/BorrowedComponents.md), [Positioning](../Architecture/Positioning.md), and [PCMF acceptance gates](../Architecture/AnimationSystemReview.md).

| Mode | Command | Contents |
|---|---|---|
| Fused (default) | `Build\cbl.bat -Task run` | Animation lab + Motion Matching + kernel displacement, surface table, foot-slip gate |
| Animation subset | `Build\cbl.bat -Task run -Mode animation` | UAL character, Motion Matching, probes, recording; movement integrates input and does not drive a kernel character |
| Physics subset | `Build\cbl.bat -Task run -Mode physics` | Capsule proxy and contact solve; add `--headless` for the fixed-script CLI |
| PCMF preview | `Build\cbl.bat -Task run -Mode pcmf` | Pure-animation PCMF preview through the minimal PCML loop; see [PCMF preview](PcmfPreview.md) |

`App/Main.cpp` consumes `--mode` and passes the remaining arguments unchanged.
`--mode animation` clears contact locomotion after parsing; an explicit `--contact`
turns it back on.

## Run

```bat
Build\cbl.bat -Task run
Build\cbl.bat -Task run -Mode animation --headless --frames 10
Build\cbl.bat -Task run -Mode physics --headless --frames 600
Build\cbl.bat -Task run -Mode physics --scenario walk
Build\cbl.bat -Task run -Mode pcmf --headless --frames 240
Build\out\dev\Demo\CBLDemo.exe --contact-probe --scene full
```

`-Task run` builds the selected preset and then runs the demo in the foreground.
Add `-Detached` to start it in a separate process. `Build\run-demo.bat -Check`
runs the headless probe set and a screenshot check; `Build\cbl.bat -Task anim` is
the equivalent task.

Interactive visual runs record input automatically to
`Build/out/recordings/anim-lab-recording-<timestamp>.csv`. Press `F9` to flush the
CSV, refresh its summary, and copy the path to the clipboard.

## Controls

| Input | Action |
|---|---|
| Left/right drag | Orbit the camera around the target |
| Wheel | Zoom |
| `W/A/S/D` | Drive the character |
| `Shift` | Run (fused mode and animation subset) |
| `F1` | Show/hide the debug panel |
| `F2` | Collapse/expand the debug panel |
| `F3` | Toggle panel language (English by default) |
| `F4` | Restore debug defaults |
| `F5` | Contact-driven ↔ kinematic movement |
| `F6/F7/F8` | Skeleton / MM curves / capsule |
| `F9` | Flush the recording CSV and copy its path |
| `Esc` | Collapse the debug panel; does not quit |
| `Ctrl+Q` | Quit |

While the panel is visible, the mouse uses absolute mode. In the 3D view,
left/right drag rotates the orbit camera; the panel area does not respond. Hide
the panel to return to relative mouse mode. `Esc` never exits the process; use
`Ctrl+Q` or close the window.

## Debug panel

Interactive runs open the panel by default with four tabs: options, animation,
performance, and physics. The panel is host-side only and does not change the
simulation. `--screenshot` hides the panel unless `--debug-ui` is set.
`--debug-page`, `--debug-language`, and `--debug-collapsed` select the startup
state. The panel defaults to English; `--debug-language zh` starts in Chinese, and
`F3` switches at runtime. Without a usable CJK font, Chinese labels fall back to
English.

See [DebugUi.md](DebugUi.md) for page contents, per-leg tuning, and shortcuts.

## Options

| Option | Effect |
|---|---|
| `--scene flat\|full\|course` | Scene; interactive default is `course`, probe default is `flat` |
| `--spawn X,Z` | Spawn position; snaps to the ground |
| `--model PATH` | Primary glTF/GLB asset |
| `--supplement PATH` | Secondary UAL asset; defaults to `UAL2.glb` or `UAL2_RM.glb` |
| `--no-supplement` | Do not merge the secondary asset or the Jog entry supplement |
| `--rm` | Use the `_RM` assets; Walk and Turn consume root motion, Run/Jog stays input-driven |
| `--no-rm-turn` | Diagnostic: skip root-motion Turn clips |
| `--fixed-dt SECONDS` | Fixed animation step |
| `--frames N` | Frame limit for headless runs or automatic exit |
| `--headless` | No window; fixed-step `TickLab()` |
| `--hidden` | Hidden window for offscreen capture |
| `--screenshot PATH` | Write a PNG before exit |
| `--no-trajectory` | Start with query and candidate trajectories hidden |
| `--no-foot-grounding` | Disable display-layer ground correction |
| `--no-foot-body-follow` | A/B: display root absorbs capsule step jumps only |
| `--contact` / `--no-contact` | Enable/disable kernel displacement; `--no-contact` matches the animation subset |
| `--no-contact-gating` | A/B: do not gate drive impulses by stance |
| `--no-material-friction` | A/B: use one design friction value, keep geometry |
| `--slip-governor` / `--no-slip-governor` | A/B: slip governor; off by default because it reduces stride |
| `--foot-lock` / `--no-foot-lock` | A/B: runtime foot lock; off by default |
| `--secondary-foot-lock` | A/B: display-layer secondary support-foot anchor; off by default |
| `--no-turn-pivot` | A/B: disable the support-foot pivot during camera turns |
| `--stride-lock` / `--no-stride-lock` | A/B: non-physical zero-slip stride velocity lock; off by default |
| `--contact-impulse` | Experimental ankle-anchored constraint impulse |
| `--no-reverse-brake` | A/B: no reverse braking hold |
| `--no-ground-follow` | A/B: body height from the capsule sphere instead of the support plane |
| `--per-foot-surface` | Per-probe surface velocity |
| `--trace-contact` | Per-tick contact, traction budget, acceleration, slip, and kernel step time |
| `--trace-coupling` | Per-tick coupling: mode, root residual, pose offset, height request, event bits |
| `--trace-mm` | Per-tick Motion Matching: clip, frame, cost, evaluated frames, search time, transition weight, foot phase, quality flags |
| `--trace-timing` | Per-120-tick phase timings |
| `--trace-ground` | Per-tick grounding readouts |
| `--debug-ui` / `--no-debug-ui` | Force the panel on/off |
| `--debug-page options\|animation\|performance\|physics` | Startup tab |
| `--debug-language zh\|en` | Startup language; default is English |
| `--debug-collapsed` | Start with the panel collapsed |
| `--help` | Print all options |

Probe flags run headless and return a non-zero exit code on failure. Use
[Testing/AnimationLab.md](../Testing/AnimationLab.md) for probe thresholds and
scenarios.

| Probe | Checks |
|---|---|
| `--contact-probe` | Grounding gate, terrain friction A/B, foot slip |
| `--fused-terrain-probe` | Fused slope height follow, stairs, steep-slope and wall blocking |
| `--direction-probe` | Per-direction slip, pose jitter, playback alignment |
| `--quick-stop-probe` | Reverse brake: stop before turning |
| `--jog-backward-probe` | Jog backward clip selection and speed gate |
| `--speed-slip-probe` | Stride speed versus body speed and foot slip |
| `--enter-probe` | Idle start, Enter wind-up, Enter-to-Loop handoff |
| `--key-brake-probe` | Movement-key braking, quick stop, reverse slip |
| `--camera-turn-probe` | Camera turn speed, support-foot slip, pivot, Lean blend |
| `--prediction-track-probe` | Predicted path versus actual displacement over 0.2–1.2 s |
| `--direction-prediction-probe` | WASD straight prediction, view-turn arc, fast-flick clamp |
| `--brake-foot-probe` | Display-pose acceleration and foot anchors at brake end |
| `--side-drive-probe` | Side-run acceleration lands on the driving leg's stance |
| `--run-steer-probe` | Run direction changes steer without stopping at Idle |
| `--hardcut-probe` | Clip switches keep an active transition |
| `--camera-spin-probe` | Fast camera spins with continuous or frozen control frame |

## Debug overlays

| Overlay | Contents |
|---|---|
| Skeleton / joint markers / body axes | Display-pose bones, joint markers, and model axes |
| Capsule preview | Wireframe capsule with the kernel half-height and radius |
| MM prediction / candidate trail | Query trajectory and the selected candidate's future trajectory |
| Foot ground probes | Sole to contact point, support surface, and normal |
| Foot decals | Footprint rectangle and rings on the support plane |
| Grounding arrows | Sole to IK target, target to support surface |
| Contact normals / contact points | Kernel support normals and contact points per foot |

These are host-side draws, not command-line switches. Enable them on the options
tab; see [DebugUi.md](DebugUi.md).

## Scenes

| Scene | Contents |
|---|---|
| `flat` | Neutral flat ground |
| `full` | Four-material strip, six steps, slope, low wall, platform, narrow beam |
| `course` | Wall, low obstacles, up/down stairs, 12°/22°/32°/50° slopes, platform, narrow beam |

The four-material strip uses asphalt μ_s 0.90, wet grass 0.55, sand 0.40, and ice
0.12. The course layout and probe thresholds are in
[Testing/AnimationLab.md](../Testing/AnimationLab.md).

## Fused tick

The fused loop runs input, intent, stride, stance, force split, kernel step,
ground follow, synchronization, Motion Matching query and pose, coupling,
display grounding, and contact sampling in that order. The kernel writes the
body state first; animation reads the same tick's state and the previous tick's
contact. Contact readouts carry a one-tick latch. The full order is in
[DemoArchitecture.md](DemoArchitecture.md).

## Behavior

- Movement is contact-driven. The intent stride sets animation cadence and the
  requested acceleration; only net propulsion after adhesion and ground
  resistance accelerates the body.
- Walk playback is distance-matched to body speed. Run and Jog play at authored
  1× while a run clip is active, so acceleration, low-traction slip, and steering
  change displacement, not cadence. A reverse brake hold hands playback to
  distance matching. On slopes, Walk playback follows actual horizontal speed.
- Run camera turns use a Lean lead at `RunCameraTurnRateRadPerSec` (2.5 rad/s)
  and do not reduce speed. The support-foot pivot is on by default
  (`--no-turn-pivot` disables it).
- Reverse input enters a zero-request brake hold: 0.10 s for walking, 0.30 s for
  running. The hold extends while speed remains above 1.5 m/s and the old
  velocity opposes the new wish.
- Key direction changes are debounced locally: a pressed change is immediate,
  a release-driven candidate must hold for 40 ms, and the last direction is kept
  for 100 ms after all keys are released.
- Display grounding is on by default. Runtime foot lock and the secondary foot
  anchor are off by default; under contact drive they stretch the leg instead of
  removing the root cause.
- Stairs and slopes use the same flat Walk clips plus display grounding. The
  project does not ship authored stair or slope locomotion.

## Build layout

All modes share one `CBLDemo` target and one host support library,
`CBLDemoKit` (window, OpenGL wrapper, renderer, scene, debug draw), defined in
`Demo/CMakeLists.txt`. `CBLDemoKit` does not link the kernel or animation layers.

| Target | Links | Contents |
|---|---|---|
| `CBLDemoKit` | SDL3, glad, ImGui, glm | Window, screenshot, debug draw, render, scene |
| `CBLDemo` | Kit, host adapters, Animation, MotionCoupling, Pcml, PhysicsLabCore | Fused, animation, PCMF preview, and physics modes |
