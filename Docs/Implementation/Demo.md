# Demo

CBLDemo is the reference demo: one executable built on SDL3 and OpenGL 3.3 that hosts the kernel, the coupling, and
the PCMF in one process. The launcher exposes three CBL layers: fused, physics showcase, and PCMF-only. The internal
reference labs are separate test entry points.

| Layer | Entry | Body owner | Animation source | What it shows |
|---|---|---|---|---|
| Fused | --mode fused | Kernel drive step | Blended PCMF field sampled from UAL | Contact-driven displacement with the full HUD |
| Physics showcase | --mode physics | Kernel drive step | One forced PCMF primitive | The kernel solve with one animation at a time |
| PCMF-only | --mode animation | Host reference integrator | PCMF field, manual or preset | The motion field alone, with no kernel body |

## Run

Build and start the default layer:

    Build\cbl.bat -Task run

Headless smoke for each layer:

    Build\cbl.bat -Task run -Mode fused --headless --frames 90 --terrain course
    Build\cbl.bat -Task run -Mode physics --headless --frames 90 --terrain stairs
    Build\cbl.bat -Task run -Mode animation --headless --frames 60

The launcher adds an incremental build, layer arguments, and the self-check:

    Build\run-demo.bat -Mode physics -Terrain slope
    Build\run-demo.bat -Mode animation
    Build\run-demo.bat -Check

-Mode accepts fused, physics, and animation. The fused layer starts on the finite course; the physics layer starts on
endless flat ground with primitive 1, Walk_Fwd_Loop; the animation layer starts manual on flat. Pass --terrain or
--primitive to open the physics layer on another terrain or animation.

## Physics layer

The physics layer is kernel-only. It plays one animation and enters it at the body-ground speed measured from the
clip contact windows. A steady loop's net contact impulse is zero, so the rows hold the measured speed; a one-shot
starts at rest and lets its authored rows accelerate. Switching --primitive re-enters at the new animation's measured
speed and direction.

Clip time runs from the tick the primitive was selected, not from the layer start: every primitive, loop or
one-shot, plays from its first frame when it is selected, and a selection made mid-run restarts it. A one-shot that
reaches its clip duration ends: the host holds the last frame, the loop closes every plant and skips the stance
release-tick fallback, and the body velocity is zeroed while its position is kept, so the body rests on the final
frame instead of coasting. A loop wraps and never ends. The headless run prints one `pcml-clip` line with the start
tick, the first and last phase, the hold tick, and the final speed; CBLUalPhysicsEnterPlays gates a Jog_Fwd_Enter
run.

The visible pose is the asset clip sampled at its own clip time. The PCMF solve, the scheduler, the plan, the
anchors, and the pose correction are not run. The detected clip contact windows open and release the plants; the
kernel drive step owns displacement. The clip keeps its authored pelvis translation: the visible root is the body
root plus the clip pelvis motion, lifted by the retarget sole plane so the mesh, not the foot-bone plane, meets the
floor. The skin and the camera follow that root. Slope gravity, the contact cone, and the energy ledger act on top
of it. The layer reports the kernel plants and a host lowest-sole slip.

The host groups the detected windows into logical stances: a loop's head fragment (starts at zero) and tail fragment
(ends at the clip duration) are one wrapped stance. It schedules the previous copy at its elapsed curve share and the
current copy at its anchor on one half-open tick grid, so the row spreads over the whole stance and the seam does not
deliver it twice. The runtime still applies the project medium: a row whose `friction` demand exceeds `mu_static`
reports `GripDemand`, and the cone may clip the row. The Studio preview omits the cone, so its slip is lower on such a
medium; this is a material difference, not a stance-model difference.
The demo's default `[medium.ground]` is 99999 (a no-clip debug supply). The Pure physics panel's ground-medium combo
and `--ground-medium N` switch to the baked `dry_asphalt` (0.9/0.9), `wet_asphalt` (0.55/0.45), or `ice` (0.1/0.05)
rows without restarting.

The clip analysis trims the swing penetration and lift rebound, drops a start-of-clip stance continuation shorter than
two source frames, and snaps the two-foot handoff to one source frame. Those edits keep the logical stance program the
same as the Studio's contact analysis; without them a mirrored side-step can sprout a false seam stance and slide.

The pure-physics host derives the contact windows and the shared ground speed in memory at startup
(`Demo/Animation/ClipAnalysis.*`), with the same rules and settings the Studio analyzer runs: bind-pose sole probe
calibration, stable source-frame runs with the swing and lift trims, the seam continuation drop, and the shared pin
solve. The host reads no Studio export. `--dump-clip-analysis` writes the result in the Studio `cbl.contact-analysis`
form for a per-clip diff against the Studio.

The physics showcase exposes the 26 Studio demo clips under their full SourceClip names. The PCMF field keeps the 20
locomotion states; the showcase adds the three remaining turn clips and the three Jog_Fwd_Enter clips. The Expanded
supplement is loaded with UAL1 and UAL2. Entry speed comes from the clip measurement.

## Controls

| Input | Action |
|---|---|
| W/S, A/D | Forward/back and strafe in the fused and animation layers |
| Left/Right | Turn |
| Shift | Run input |
| Drag with either mouse button, wheel | Orbit and zoom; the panel takes precedence under the pointer |
| T | Next terrain: flat, course, slope, stairs in fused; flat, slope, stairs elsewhere |
| F1 | HUD in fused and physics; the dedicated panel in animation |
| R | Reset the loop, the world window, and the motion-field labels |
| Ctrl+Q | Quit |

The physics layer auto-drives its selected primitive. The animation layer starts in manual 8-way mode; --auto-drive or
--preset N runs one of its scripted field patterns. The fused HUD and the physics panel select the forced primitive;
the physics and animation panels also select the terrain, and the animation panel selects the movement preset in
auto-drive.

## HUD

The fused HUD shows the full kernel and coupling state: frame, tick, health, body position and speed, normals and
per-foot load, the applied directive and its active animations/weights/contact indices/release ticks, the plants,
the plan and prediction, the field weights, the ledgers, contact holes, and the quality flags. The physics layer draws
the header, body, directive, kernel, and quality blocks; plan, pattern, field, prediction, and correction rows are not
computed there. The animation layer uses its dedicated panel: mode, input, active animation, body and limb phase,
speed, pattern, weights, the last transition, and health. T cycles the terrain in both windows.

See [Debug UI](DebugUi.md) for the readouts and their meaning.

## Flags

| Flag | Argument | Role |
|---|---|---|
| --mode | fused, physics, animation | Select the layer |
| --primitive | index | Forced physics primitive; 1 is Walk_Fwd_Loop, 0..25 selects the showcase |
| --ground-medium | index | Baked ground medium; 0 is the default no-clip medium, 1 dry asphalt, 2 wet asphalt, 3 ice |
| --auto-drive | - | Run the animation layer's scripted field pattern |
| --preset | index | Animation-layer movement preset |
| --terrain | flat, course, slope, stairs | Start terrain |
| --headless | - | Run without a window |
| --frames | count | Fixed frame count before exit |
| --trace | - | Print the per-tick trace |
| --trace-align | - | Print the worst joint distance |
| --align-limit | m | Gate the retarget alignment |
| --no-ual | - | Use the procedural reference skeleton and field |
| --drive-bank | path | Bank source directory with ProjectConfig.toml and LocomotionProfile.toml; default Demo/Assets/Config |
| --fixed-dt | seconds | Fixed host delta |
| --log-dir | path | Log root |
| --no-log | - | Disable the session |
| --log-level | debug, info, warn, error | Minimum demo.log level |
| --log-selftest | - | Validate the three session files before exit |
| --screenshot | path | Capture before exit; requires --frames and a visual run |
| --hide-ui | - | Hide the HUD and the showcase panel for a clean capture |
| --hide-hud | - | Hide the left HUD and keep the showcase panel |
| --hide-debug | - | Hide the skeleton, contact evidence, and foothold overlays |
| --camera-pitch | radians | Initial orbit elevation (capture framing; default 0.18) |
| --camera-target-lift | m | Raise the orbit target above the body (capture framing) |
| --dump-clip-analysis | path | Write the Studio contact analysis of every showcase clip as a `cbl.contact-analysis` TOML |
| --hidden | - | Create a hidden window for capture |
| --help | - | Print the full flag list |

## Parameters

The runtime knobs are the flags above, the terrain, the forced primitive, and the movement preset. The authored values
are not demo flags: see [Locomotion profile](../Reference/LocomotionProfile.md) for the rows and
[Project config](../Reference/ProjectConfig.md) for the character, world, analysis, and binding.

## Tests

CTest registers CBLPcmfFusedHeadlessSmoke, CBLUalPhysicsDefaultShowcase, CBLUalPhysicsHeadlessSmoke,
CBLPcmfAnimationHeadlessSmoke, CBLDemoAnimationField, CBLPcmfInfiniteStairs, CBLUalRetargetAlign, CBLDemoLogSelfTest,
CBLDemoBankLoad, and CBLUalPhysicsEnterPlays. CBLDemoBankLoad runs the physics layer with --drive-bank and requires
the bank line; CBLUalPhysicsEnterPlays requires the one-shot Enter phase line. Test/Demo/PcmlTest.cpp covers body
ownership, forced primitive selection, terrain, directive causality, lease ticks, correction and debt, anchors,
display root, and determinism. Build\run-demo.bat -Check runs the layers, the alignment gate, the log self-test, and
a screenshot.

## Related documents

- [Demo architecture](DemoArchitecture.md): the layers, the tick, and the source layout.
- [Debug UI](DebugUi.md): HUD and readouts.
- [Project config](../Reference/ProjectConfig.md) and [Locomotion profile](../Reference/LocomotionProfile.md): the data.
