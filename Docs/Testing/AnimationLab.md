# Animation lab

This page describes the reference Motion Matching test scene. It is a comparison baseline, not the target animation architecture; the target is the physics-coupled motion field in [Motion adaptation](../Architecture/MotionAdaptation.md).

## Purpose

`CBLDemo --mode internal-reference-animation` is the internal complete Motion
Matching comparison lab. Layer 3 is the PCMF motion field
([PcmfPreview](../Implementation/PcmfPreview.md)); this lab is not exposed by the
launcher:

- Loads `UAL1.glb` and merges `UAL2.glb` clips into the same skeleton by node name. Sprint clips are not loaded.
- Builds a database with 57 features (39 base and 18 environment) and searches it with AABB or brute force.
- Separates the query pose from the final output pose, so foot lock does not feed back into the next search.
- Uses inertialization for transitions and foot lock for planted feet.
- Does not use LMM, generative motion, or direction patch assets.

The animation subset integrates input directly. It does not start a kernel
character. The internal `--mode internal-reference` fused path runs the same lab
with the CBL kernel as the displacement authority. See [Demo.md](../Implementation/Demo.md)
and [DemoArchitecture.md](../Implementation/DemoArchitecture.md).

## Run

Open the visual lab. Interactive startup defaults to the course scene:

```cmd
Build\out\dev\Demo\CBLDemo --mode internal-reference-animation
```

Run a headless smoke test without a window:

```cmd
Build\out\dev\Demo\CBLDemo --mode internal-reference-animation --headless --frames 10
```

Select a scene, model, or screenshot:

```cmd
Build\cbl.bat -Task run -Mode animation --scene course
Build\cbl.bat -Task run -Mode animation --scene flat
Build\cbl.bat -Task run -Mode animation --model Demo/Assets/UniversalAnimationLibrary/UAL1.glb
Build\cbl.bat -Task run -Mode animation --frames 180 --hidden --screenshot animation-lab-idle.png
```

Without `--scene`, interactive startup uses `course`. Probes and `--headless` keep their flat default, except `--terrain-probe`, `--fused-terrain-probe`, and `--prediction-probe`, which require and select `course`. `--scene full` opens the integrated scene.

## Controls

| Input | Action |
|---|---|
| W / S | Move forward or backward relative to the camera. |
| A / D | Move left or right relative to the camera. Shift does not change the strafe or back tier. |
| Shift + W/A/S/D | Run. Uses authored Run clips when present, otherwise the eight Jog loops as an 8-way continuous layer. |
| Left stick | Continuous direction and analog speed over the eight Walk clips. |
| Mouse movement | Rotate the view when the cursor is locked. |
| Wheel | Zoom. |
| F9 | Flush the automatic CSV, refresh the summary, and copy the CSV path to the clipboard. |
| F1 / F2 / F3 | Show or hide the debug panel, collapse or expand it, switch Chinese and English. |
| F4 / F5 | Restore startup defaults, toggle contact-driven and non-physical displacement. |
| F6 / F7 / F8 | Toggle skeleton, Motion Matching prediction curves, and capsule preview. |
| Esc | Collapse the debug panel. Does not exit. |
| Ctrl+Q | Exit the Demo. |

The debug panel is visible at startup, so the mouse starts in absolute mode: drag with the left or right button in the 3D view to rotate. After F1 hides the panel, mouse movement rotates the view directly. There is no jump, scene switch, or pause control.

## Scenes

| Scene | Contents |
|---|---|
| `flat` | Neutral flat ground from `TestScene::BuildFlat`. |
| `full` | Integrated `TestScene::Build()`: four material strips, steps, a ramp, and obstacle boxes. |
| `course` | The lab terrain course: wall, low steps, stairs, slopes, platform, and beam. |

The course geometry, collision, and probe expectations share `CourseLayout` in `Demo/Kit/Scene/TestCourse.{h,cpp}`. Changing the terrain changes the rendering, collision, and assertions together.

![Animation lab test course: wall, low steps, stairs, slopes, platform, and beam](../Assets/anim-course-overview.png)

![Character on the stairs, with each foot on a different tread](../Assets/anim-course-stairs.png)

| Zone | Terrain | Probe gate |
|---|---|---|
| `wall` | 12 m long, 2.4 m high wall | Stops at wall minus radius within 0.06 m and returns to Idle. With W+D, X stops and Z slides more than 2.5 m at more than 0.6 m/s. |
| `steps` | Low boxes at 0.15 / 0.25 / 0.45 m | Peak 0.25 m within 0.02 m. The 0.45 m box stops at face minus radius within 0.08 m. |
| `stairs` | Six risers up (0.18 m rise, 0.35 m tread), 1.5 m landing, six down | Peak 1.08 m within 0.03 m; descent returns to ground; support height difference above 0.08 m; no penetration when idle across treads. |
| `slope12` / `slope22` / `slope32` | Ridge slopes with 3 m rise and 3 m fall | Peak equals 3·tanθ within 0.08 m; support normal y equals cosθ within 0.06 m; descent returns to ground; the low side edge is climbable. |
| `slope50` | 50-degree control slope with 2 m rise and fall | Stops at the slope foot within 0.12 m and does not rise above 0.10 m. |
| `platform` | 1.2 m platform reached by six 0.20 m steps | Peak 1.20 m within 0.03 m; leaving the far edge returns to ground. |
| `beam` | 0.34 m wide, 0.25 m high beam | Stays on the beam for at least 2 s. |

The movement shell has four behaviors that serve displacement only, not animation scoring:

- Rendering and collision are written from the same parameters. Foot traces hit the visible surface.
- `ResolveHorizontalCollisions` performs circle versus AABB collide-and-slide. A box whose top is no higher than foot plus step height is climbable; otherwise it pushes the character out and removes normal velocity. Triangle side walls use the local top-edge height, so a low slope edge is a step and a high edge is a wall.
- `StickToGround` snaps upward immediately and limits downward motion by `MaxFallSpeedMps`. A support normal steeper than `MaxWalkableSlopeCos` (default cos 45 degrees) removes the uphill component while leaving lateral motion along the edge.
- `UpdateMovementBlocked` marks `Blocked` when actual horizontal displacement stays below 25% of the command for 0.10 s. The query then becomes Idle-only until the character moves again.

Use `--spawn X,Z` to start on a terrace or platform. The spawn point traces down to the terrain surface. Combine it with `--cam-yaw`, `--cam-pitch`, and `--cam-distance` for manual checks.

```cmd
Build\cbl.bat -Task run -Mode animation --scene course --spawn 4,0 --cam-yaw 3.14159
```

## Terrain probes

`--terrain-probe` runs the whole course without a window. Each zone starts from a `CourseLayout` anchor, holds W for a fixed tick count (and D for the wall slide case), then checks displacement, height, slope, and blocking. It drives the real `TickLab()` and the same movement path as interactive play.

```cmd
Build\cbl.bat -Task run -Mode animation --terrain-probe --scene course
```

The probe prints `TERRAIN ... PASS/FAIL` per zone and `TERRAIN_PROBE OK|FAIL` at the end. It rejects `--rm` because the gates are calibrated against input-integrated fixed-tick displacement. It also covers low-side slope entry (`slopeSideLow`) and a wall made only of vertical triangles (`blockedWall`).

`--fused-terrain-probe` runs the same scene through the kernel displacement layer. It checks slope height following, single-tick rise against the ideal slope rise, stair ascent and descent, the 0.20 m platform step, obstacle blocking, and 50-degree blocking. It also checks per-foot `stanceFloat`, `soleGap`, `solePen`, `footStep`, and `jumps`. The slope passes cover uphill, downhill, reverse approach, lateral, cross-ridge, sprint, downhill sprint, and edge cases. See [grounding-and-slopes.md](../Research/grounding-and-slopes.md).

```cmd
Build\cbl.bat -Task run -Mode fused --fused-terrain-probe --scene course
```

## Display-layer grounding

UAL has flat Walk clips, not stair or slope clips. After Motion Matching, the final display pose passes through a grounding layer implemented in `Demo/Reference/Animation/FootGrounding.*`. The Demo connects it to `SceneCollision` probes in `Lab/LabFootGrounding.*`. It changes only the display pose; it does not write the query, search, `MotionReport`, or runtime foot-lock state. Flat ground, stairs, and slopes use one path.

Each foot probes the ball, heel, and sole center. Probes start 0.24 m above the sole and trace 0.60 m down, so higher treads and floating platforms are outside the window. The foot uses the highest reachable support, latches contact, freezes the support plane, rebases the display root, and applies per-foot vertical IK.

Key limits:

- Contact uses a static displacement window of -0.04 m to +0.05 m.
- Release requires 0.25 m of clearance, 0.08 s hold time, and no upward model-space motion.
- Root rebase is clamped to 0.30 m.
- The foot target is support height plus 6 mm, with a 3 m/s lift and drop limit.
- The root rebase is written to the display root only, not to `Movement.Position`.

`--no-foot-grounding` disables the layer for A/B. `--foot-debug` draws the sole target, target-to-support segment, and support normal. `--trace-ground` prints the same values each tick.

## Recording and replay

- Visual mode records automatically from the first frame. CSV files go to `Build/out/recordings/anim-lab-recording-<timestamp>.csv` and flush every 60 ticks. Columns include WASD and Shift, orbit camera, character position and yaw, velocity, wish direction, six trajectory samples, current clip, cost, and blend weight. The header records `automatic=1`, `continuous=0/1`, `move_turn_rate`, and `fast_turn_rate`. `--replay` restores these values.
- `<csv>.summary.txt` refreshes every 2 s and writes a final summary on exit. It reports clip distribution, `Walk_Bwd` frames, frames that chose Bwd while forward input was held, Turn frames, clip switches, moving and transition frames, and the maximum body-view angle.
- The console prints `ANIM_RECORDING` and `ANIM_RECORDING_SUMMARY` absolute paths. The title shows `REC`. F9 only forces a flush, summary refresh, and path copy.
- `--replay PATH` replays without a window. It restores the recorded assets and settings, sets the camera and keys each tick, and calls the real `TickLab()`. It prints `REPLAY_T`, `REPLAY_MISMATCH`, `REPLAY_SUMMARY`, and `REPLAY_OK` or `REPLAY_FAIL`.
- A replay requires zero mismatches within the same build. A recording from another behavior version fails with `REPLAY_FAIL`; the file is not corrupt.
- `--record-selftest` runs script input, CSV write, parse, and replay as the CTest regression for the recording chain.

## Probes

| Probe | Checks |
|---|---|
| `--terrain-probe` | Course zones, low-side slope entry, and the triangle-only wall. |
| `--fused-terrain-probe` | Kernel displacement and per-foot gates on the course. |
| `--prediction-probe` | 1.2 s visibility, wall contact and slide, step blocking, and slope handling. |
| `--direction-prediction-probe` | Straight WASD changes versus bounded arcs while turning the camera. |
| `--prediction-track-probe` | Predicted 0.2-1.2 s path against the actual path after the camera stops. |
| `--steady` / `--stop-probe` / `--start-probe` / `--transition-probe` | Steady walking, stop timing, start timing, and transition ankle speed. |
| `--sprint-probe` | Walk to Run, 8-way run, turn while running, Shift release, and full stop. |
| `--turn-probe` / `--turn-move-probe` / `--reverse-probe` / `--camera-spin-probe` | Standing turns, moving turns, camera reversal, and fast camera spin. |
| `--fore-aft-probe` / `--continuous-probe` / `--native-8-probe` / `--opposite-probe` / `--keyboard-8way-probe` | Direct fore-aft and lateral switches, continuous blending, native 8-way selection, key pairs, and keyboard direction changes. |
| `--contact-probe` / `--direction-probe` / `--quick-stop-probe` | Fused contact gates, per-direction displacement and absolute per-plant slip, and reverse braking. |
| `--input-buffer-probe` / `--jitter-probe` / `--enter-probe` / `--key-brake-probe` | Key noise, fast alternation, Enter windup, and braking with movement keys only. |
| `--camera-turn-probe` / `--brake-foot-probe` / `--side-drive-probe` / `--run-steer-probe` / `--hardcut-probe` | Turning while holding a direction, brake foot behavior, drive-leg alignment, run steering, and transition presence. |
| `--monkey` / `--spin` / `--cost-probe` / `--record-selftest` | Randomized input, leg geometry, query cost diagnostics, and recording round trip. |

CTest targets, full gate wording, and the complete probe list are in [Testing/README.md](README.md).

## Common options

| Option | Effect |
|---|---|
| `--scene` (`flat`, `full`, `course`) | Select the scene. Interactive default is `course`; probe and headless default is `flat`. |
| `--contact` / `--no-contact` | Enable or disable kernel displacement. The animation subset defaults to off. |
| `--rm` | Use `UAL1_RM` and `UAL2_RM`. Walk and Turn consume `RootDelta`; Run and Jog use input integration. |
| `--model PATH` / `--supplement PATH` / `--no-supplement` | Select the main asset, the UAL2 supplement, or disable the supplement. |
| `--no-diagonal` | Fall back to four cardinal Walk clips for search. The continuous layer still uses eight clips. |
| `--no-continuous` | Fall back to single-clip Motion Matching. |
| `--camera-freeze` | Enable the inspection mode that freezes the control frame for 0.15 s when the camera outruns the character. |
| `--no-foot-grounding` | Disable display-layer grounding. |
| `--no-ground-follow` / `--vertical-snap` | A/B switches for body ground following and normal support impulse. |
| `--no-contact-gating` / `--no-material-friction` / `--foot-lock` / `--slip-governor` | Fused contact A/B switches. |
| `--trace-mm` / `--trace-coupling` / `--trace-timing` / `--trace-ground` / `--trace-contact` | Print Motion Matching, coupling, timing, grounding, or contact diagnostics. |
| `--headless` / `--frames N` / `--hidden` / `--screenshot PATH` | Select headless mode, frame limit, hidden window, or final screenshot. |
| `--seed N` / `--fixed-dt N` | Monkey seed and fixed animation step. The default step is 1/60 s. |
| `--debug-ui` / `--no-debug-ui` / `--debug-page` / `--debug-language` / `--debug-collapsed` | Debug panel startup state. |

The full fused Demo option list is in [Demo.md](../Implementation/Demo.md). Debug panel pages and overlay behavior are in [DebugUi.md](../Implementation/DebugUi.md).

## Tests

```cmd
Build\cbl.bat -Task test
```

Animation CTest entries run the real `TickLab()` through the internal `CBLDemo --mode internal-reference-animation` alias; layer 3 itself is `--mode animation`. Fused entries use `CBLDemo` in the default mode. Test names, labels, and gates are in [Testing/README.md](README.md).

## Known limits

- Motion Matching is the classic database version. There is no LMM or neural search.
- The animation subset does not run kernel contact solving. The fused Demo does.
- The course in the animation subset is a movement shell with rendering and box or triangle collision. It has no jump, gravity, slope-conforming pose, or slide down steep slopes. Slope limits block uphill motion only.
- The terrain animation is still flat Walk content. Display grounding fixes the support surface, display root, and per-foot IK, but there is no authored stair gait, horizontal stance-foot lock, or footstep planning. Feet can slide, land on tread edges, or let a swing foot pass through a riser for a frame.
- This is the reference Motion Matching baseline. It is not the target PCMF; its stair numbers, grounding behavior, and probes are comparison data, not goal acceptance. The PCMF specification and gates are in [Motion adaptation](../Architecture/MotionAdaptation.md).
- The display root rebase does not write `Movement.Position`. The capsule height still comes from the movement shell, so the visible pose and the physical proxy can differ by up to 0.30 m. Camera follow smoothing is separate.
- Slope foot pitch is a single rotation. There is no per-toe or per-heel twist. On a steep slope the trailing foot can leave the surface by a few centimeters when leg length runs out. A rigid foot on a convex ridge touches only the ridge line.
- A foot beyond an edge has no support within 0.60 m below it and keeps its authored pose outside the edge. This is the physical result of extending a foot over a drop, not a grounding failure.
- Foot lock, pose-space ground rebase, the root ledger, and long-horizon search exist in the runtime and tests but are not wired into the lab acceptance path.
- Run uses the eight Jog loops with a continuous 8-way blend. The generated `Jog_Enter` is the only authored entry clip; there are no authored Run or Jog stop clips. Walk start uses Motion Matching and inertialization.
- Moving turns use a rate-limited control frame, the continuous direction layer, Lean blending, and a display pivot lock. There is no authored moving-turn clip; the pivot lock absorbs residuals and cannot change the contact budget.
- Forward prediction handles collision truncation, wall sliding, and steep-slope blocking. It does not avoid or navigate around obstacles. It handles downward ground and slope hits plus box proxies; arbitrary vertical triangle walls are covered by the movement shell's `Blocked` fallback.
- The debug panel and overlays are host-side drawing. Probes and headless runs do not initialize ImGui.
- Numeric gates catch jumps and foot slip. They do not replace visual review of animation quality.
- The per-leg force cut and the dedicated slip probes use the absolute contact-to-anchor distance; the rate is diagnostic. Camera-turn, start, and turn remain motion-quality probes on sole-speed maxima. See [Foot slip metric](../Architecture/SlipMetric.md).
