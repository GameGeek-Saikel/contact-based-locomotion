# Debug UI

## Showcase layers

All three showcase layers draw the PCMF HUD: tick/kind, body and kernel state,
normal force, displacement, foot slip, plan/lease, pattern, phase, field
weights, anchors, prediction debt/holes, and quality flags. The fused HUD adds
kernel force rows; the pure-animation layer omits them by design.

Each non-fused layer also has a dedicated `Pure physics showcase` or
`Pure animation showcase` window:

| Window | Controls | Live data |
|---|---|---|
| Pure physics | animation by name, terrain | total normal force, per-foot load, displacement, speed, support contacts, per-foot slip |
| Pure animation | movement preset, animation, terrain | reference speed/phase, active top-k animation names and weights |

`T` cycles the terrain. The animation layer exposes four movement presets:
Walk->Jog speed blend, direction sweep, turn in place, and forced animation.
The HUD footer shows the current run's log directory; see
[Demo](Demo.md#run-logs) for the file contents and self-test options.

## AnimationLab panel (internal test lab)

Layer 3 (`--mode animation`) uses the same fixed-width Pure physics-style panel
described below (motion-field regime/direction, input/strafe, pose-matching top-k,
transitions), so it does not scale or add bespoke styling. The interactive
AnimationLab panel in this section belongs to the internal
`--mode internal-reference` / `internal-reference-animation` test entry points.
The panel scales with the window's short edge and stays anchored to the top-right
corner. It reads and writes host-side state only: it is not part of the tick
order, does not write assets, and with default settings it does not change
physics, slip, or probe readings. The per-leg drive and slip overrides are the
exception: editing them intentionally changes host tuning. Closing the panel,
collapsing it, or turning off overlays leaves the simulation bit-identical. The
panel starts in English.

The per-leg slip limit controls the absolute contact-to-anchor warning and force
derate. The rate shown in parentheses is diagnostic; see
[Foot slip metric](../Architecture/SlipMetric.md).

![Options tab](../Assets/debug-panel-options.png)

## Files

| File | Responsibility |
|---|---|
| `Demo/App/AnimationLab/Visual/LabDebugUi.*` | ImGui lifetime, style, four tabs, ImDrawList plots |
| `Demo/App/AnimationLab/Lab/LabTuning.*` | Per-clip per-leg drive overrides, connectivity filter, clip names |
| `Demo/App/AnimationLab/Lab/LabDebugControls.cpp` | Physics/kinematic switch, material friction table, startup-default restore |
| `Demo/App/AnimationLab/Lab/LabKernel.cpp` | Reads overrides: per-leg drive, wind-up, follow-through, direction, brake, slip limit |
| `Demo/App/AnimationLab/Visual/AnimationLabMain.cpp` | Shortcuts, mouse routing, skeleton/capsule/decal/probe drawing |

## Open and shortcuts

Interactive runs show the panel by default. `--screenshot` hides it for clean
documentation captures; `--debug-ui` forces it on. `--debug-page`,
`--debug-language zh|en`, and `--debug-collapsed` set the startup state.

| Input | Action |
|---|---|
| `F1` | Show/hide the panel |
| `F2` | Collapse/expand; the title-bar arrow does the same |
| `F3` | Toggle English/Chinese |
| `F4` | Restore startup defaults |
| `F5` | Contact-driven (CBL) ↔ kinematic |
| `F6/F7/F8` | Skeleton / MM prediction / capsule |
| `F9` | Flush the recording CSV and copy its path |
| `Esc` | Collapse the panel only; when a text field has focus, ImGui handles it first |
| `Ctrl+Q` | Quit |
| Left/right drag | Orbit the camera while the panel is visible; panel area does not respond |
| Wheel | Zoom outside the panel; scroll the active tab inside it |

![Collapsed panel](../Assets/debug-panel-collapsed.png)

A collapsed panel keeps the title bar, tick, latest timing, current clip, and
displacement mode visible. `F2`, the title-bar arrow, or the footer button
expands it. The panel uses absolute mouse mode while visible and returns to
relative mode when hidden; both switches discard one warp motion to avoid a
90° camera snap.

## Options tab

- **Locomotion mode**: contact-driven (CBL kernel) or kinematic (input
  integration). A kinematic run produces no contact load or slip readouts and is
  the non-physical reference.
- **Overlays**: skeleton, joint markers, MM prediction, MM candidate trail,
  capsule preview, foot decals, foot ground probes, grounding arrows, contact
  normals, contact points, body axes.
- **Physics and grounding**: display grounding, foot-driven body height, body
  ground follow, support-normal impulse, contact drive gating, material friction
  table, slip governor (experimental), per-foot surface velocity, secondary foot
  anchor, turn support pivot.
- **Tracing**: per-tick profiling, contact trace, MM trace, coupling trace,
  120-tick timing summary.

Overlays draw host-side readouts only. Bone lines come from the display pose
multiplied by the character transform. The capsule uses the kernel half-height
and radius and draws full hemispherical caps. Footprints lie on the support
plane; probes draw sole → target → support surface and the normal.

Foot decals are on by default. Each entry into stance stamps a footprint at the
landing point, oriented to that foot. The ring buffer holds 32 entries and drops
the oldest only after 30 s when more than 10 remain.

![Skeleton, capsule, and footprint overlays](../Assets/debug-overlays.png)

## Animation tab

![Animation tab](../Assets/debug-panel-animation.png)

The current-clip information section starts collapsed. The left column lists
clips connected to the locomotion graph; you can filter by name and follow the
current clip. The right column edits per-leg kernel drive overrides for the
selected clip. Jump, Land, Roll, Swim, Crouch, and the removed Sprint clips are
not connected to the locomotion query and are not listed.

Overrides are stored per clip and per leg. Values are physical quantities, not
animation multipliers. Defaults are bit-identical to authored behavior;
`automatic` keeps the speed servo or the kernel's global value. Only a foot in
stance can push. A swing foot never moves the body because of a drive override.
Unoverridden legs still follow stride authority and contact friction.

| Parameter | Unit | Meaning |
|---|---|---|
| Drive force | N | Requested drive for this leg; the static friction cone, load transfer, and power budget still cap it |
| Wind-up | s | Time from stance start to full force; 0 = full force immediately; stride-driven Run/Jog skips it |
| Follow-through | s | Decay time after the leg leaves stance while still touching; 0 = cut force immediately |
| Drive direction | deg | Rotates this leg's drive around world Y; set per leg |
| Brake coefficient μ_b | — | This leg's brake coefficient; weighted by contact load into the body brake channel |
| Slip limit | m | This leg's absolute slip limit; 0.045 m reference; green = within, red = over; exceeding it derates only this leg's drive |

A direct drive force temporarily disables that leg's stride conveyor so the force
is visible. Untouched legs keep stride authority. Both stance feet create
anchors and measure slip separately. Slip is the horizontal distance from the
current lowest sole contact point to the plant anchor (first recorded within 12 mm of the
support plane), shown in mm; the rate in
m/s is diagnostic only. Swing and foot change frames keep the last valid reading
instead of flashing zero or `--`.

The left/right leg summary at the top of the right column always shows requested
force and absolute slip. Each leg has its own tab. A live-readout section, collapsed
by default, shows load share, force charge, absolute slip, peak, limit, and the
diagnostic rate. Copy, apply, and reset
buttons change only the host tuning table, never clips, the database, or assets.
If the selected clip is not the one playing, the panel warns and offers **apply
to current playback**. Otherwise the values take effect only when that clip plays.

The bottom of the tab has global overrides for moving turn rate and large-turn
rate. Zero uses the default tiers (2.5 rad/s and 6.0 rad/s).

## Performance tab

![Performance tab](../Assets/debug-panel-performance.png)

Each render frame reads the latest tick's phase timings from
`LabApp::TickTiming`:

| Phase | Contents |
|---|---|
| Tick total | Full `TickLab` |
| Physics / movement | Input, authority, kernel displacement |
| Kernel solve | `StepDemoHostCharacter` |
| Query assembly | `BuildMotionQuery` |
| MM runtime | `MotionRuntime::Tick` |
| Pose layer | Display pose copy, upper body, pivot |
| Display grounding | `UpdateFootGrounding` |
| Contact sampling | Per-foot contact, slip, ratio window |
| MM search | Search microseconds for this tick; nonzero only on search frames |
| Render frame | Wall-clock frame time |

Plots use ImGui's ImDrawList with one shared time axis and a fixed capacity of
180 samples. Hover shows every series at that sample. Ranges snap to readable
decimal ticks. Turning per-tick profiling off freezes the history instead of
dropping curves to zero. Profiling is enabled only in the visual host; probes
and headless runs pay no sampling cost.

## Physics and feet tab

![Physics and feet tab](../Assets/debug-panel-physics.png)

The tab starts with per-leg absolute slip/limit, then displacement state and
physics checks. The checks are:

- Friction cone: `F_body <= T`.
- Request ledger: `F_req = T + F_slip`.
- Contact load: stance has a normal load.
- Foot-slip gate: the code/animation cumulative ratio is within ±5%, no alarm
  window is open, and each plant's absolute contact slip peak is within its
  per-leg limit.

**Forces and accelerations** is collapsed by default. It shows requested,
adhesive, and resistance force; slip and net propulsion; `a_req`/`a_body`;
`a_avail`/`a_applied`; `s = F_slip / F_req`; `r = R / capacity`; force charge and
stance duty; wind-up and contact lag; available traction; power budget and
active torque.

**Foot-ground slip** shows the body slip ratio, slip state, code and
animation distance, alarm windows, max/mean absolute slip, the maximum plant
slip peak, teleport and roll-switch counts, speed scale and playback alignment,
and the mean per-leg limit and μ_b. Drive-foot world slip and the slip-rate
ratios are labelled diagnostic. The plot draws the 0.95–1.05 green band. The
per-foot contact table lists phase, load, μ, absolute slip, plant peak, rate,
that leg's limit, and `F_body`. The per-foot grounding table lists phase,
clearance, lift, sole Y, and support surface Y.

In kinematic mode the page shows the frozen last kernel readouts. If the process
never assembled a kernel, it shows a hint; press `F5` or use the options tab to
switch back.

## Defaults

**Restore defaults** (`F4` or the footer button) returns to the startup snapshot:

- All clip overrides return to `LabClipTuning{}`.
- `LabApp::Settings` returns to startup values, so the internal
  `--mode internal-reference-animation`, `--no-foot-grounding`, and similar
  command-line choices are respected.
- Kernel settings return to startup values; when ready, the kernel reactivates
  with the startup contact/kinematic mode.
- Foot lock, secondary anchor, and turn pivot anchors are cleared.
- The material friction table is rewritten from the startup switch. Slip
  history, per-tick history, and footprint history are cleared.
- Overlays return to startup defaults, so `--no-trajectory` and `--foot-debug`
  choices are respected.
- Language, tab, and panel visibility are not data and remain unchanged.

`F4` and the footer button share `ResetLabDebugState`; there is no second
definition of "default".

## Command line

| Option | Effect |
|---|---|
| `--debug-ui` / `--no-debug-ui` | Force the panel on/off; interactive default is on, `--screenshot` default is off |
| `--debug-page options\|animation\|performance\|physics` | Startup tab |
| `--debug-language zh\|en` | Startup language; English is the default |
| `--debug-collapsed` | Start collapsed |

Chinese labels fall back to English when CJK glyphs are unavailable, so the panel
never draws missing-glyph boxes.

## Test

`CBLDemoLabTuningTests` is a host-only regression with no window and no GLB
loading. It covers default overrides, clip count after reset, per-leg accessor
bounds, and connectivity filtering that excludes Jump/Land/Roll/Swim/Crouch/Sprint.

```bat
Build\cbl.bat -Task all
Build\cbl.bat -Task gate
Build\cbl.bat -Task format
```
