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

Build and start the default layer (pure physics):

    Build\cbl.bat -Task run

Headless smoke for each layer:

    Build\cbl.bat -Task run -Mode fused --headless --frames 90 --terrain course
    Build\cbl.bat -Task run -Mode physics --headless --frames 90 --terrain stairs
    Build\cbl.bat -Task run -Mode animation --headless --frames 60

The launcher adds an incremental build, layer arguments, and the self-check:

    Build\run-demo.bat -Mode physics -Terrain slope
    Build\run-demo.bat -Mode animation
    Build\run-demo.bat -Check

Pure physics is the default: `CBLDemo.exe` without `--mode` starts it. -Mode accepts fused, physics, and animation.
The fused layer starts on the finite course; the physics layer starts on endless flat ground with primitive 1,
Walk_Fwd_Loop; the animation layer starts manual on flat. Pass --terrain or --primitive to open the physics layer on
another terrain or animation.

## Asset root and release packages

The host resolves the asset root at run time: the `CBL_ASSET_DIR` environment variable, then `Demo/Assets` next to the
executable, then the build-time source tree. A source build keeps reading the checkout; a packaged build runs from any
folder and still finds its GLBs.

Build\package-megagrants.ps1 builds the release preset and the Studio, then writes the Win64 demo and Studio upload
archives under Build/out/megagrants with their SHA-256 manifest.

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

Each tick the host probes the reference world under both mesh soles. A loaded stance foot is pinned to its touchdown
point, the sole is tilted to the terrain normal, and a two-bone IK places the ankle so the boot, not the bone plane,
rests on the surface. The knee remembers the authored knee facing from the raw clip, not the pelvis yaw or the travel
direction. Its lateral coordinate is solved in the authored knee plane and the thigh roll keeps local forward on that
same direction, so a lateral or diagonal step changes the foot position but not the knee facing. On a slope the
authored knee can sit behind the hip-ankle line; preserving that side would solve a reverse bend. The probe uses the retargeted
mesh-to-bone sole offset, and the tilt is rate-limited. The toe and heel are probed separately from the centre. A
toe-first contact follows the toe without pinning the centre; the stance anchor is created only when both ends are
down, so the boot rolls into the slope instead of being pulled down by its midpoint. This also keeps a stair edge or
cross-slope from leaving half of the boot buried while the centre looks clear. Flat ground does not slide the planted
sole to follow the body; if
the leg reaches its limit there, the foot releases into a smooth swing instead. On a slope, a reach-limited
stance may slide the sole target a few millimetres along the plane toward the hip instead of clamping the ankle
upward, so the boot stays grounded. When the body overruns the anchor, the foot drops the pin and follows the surface
under the animated position for the rest of that stance. The pose correction is first-order eased in and out, so a
contact does not snap the boot onto the ground and a release does not snap it back to the authored swing. A swing foot
only corrects penetration, and a sole, toe, or heel already below the surface is lifted in that tick rather than
waiting for the blend, because a fast run can otherwise stay buried for its whole short stance. A reach-clamped stance
keeps the IK pose with the knee on the body-forward pole instead of restoring the authored backward pose, whose knee
can hyperextend. The HUD reports the probe hit, the lock or follow state, the sole
gap, the terrain slope, and the foot-to-surface alignment per limb.

The plant load is the true normal load: `N = m g cos(theta)` from the support-plane normal, split by the measured
foot normals. The drive cone, the friction capacity, and the HUD use that load, and the slope gravity channel uses
the same normal. The detected contact window is the contact program: a scheduled stance keeps its leg load even
when the probe momentarily reports a gap, so the gravity support cannot drop out and send the body downhill. The
foot adapter still applies the anchor or surface follow; the slope-normal fallback supplies the load until the probe
returns. A swing window drives nothing.

The render pass blends the previous and current fixed-tick pose, root, body, and yaw by the accumulator fraction.
A display faster than 60 Hz therefore interpolates between simulation ticks instead of repeating the last pose; a
deterministic capture with one tick per frame disables the blend.

The pure-physics host derives the played action's support duty from its detected contact windows and passes it to the
kernel. The support ramp can preload in flight because its force is not applied until a plant is loaded; a short
Jog stance therefore starts near the authored per-limb `force_rise` target instead of starting from zero. With each
limb's `max_force`, the kernel adds the strength-limited up-slope support. For a short-duty gait the support load is
extended by the measured toe/heel contact, and each limb's `peak_power` caps that limb's delivered force at its peak
power for the current speed; zero disables the cap. A downhill governor clamps only the down-slope velocity component
to `max(reference walk, reference run) * (1 + 0.5 sin(theta))`, so gravity cannot run the body away without bound.
The support force is applied only during loaded plants. Flat ground gets zero support; a 33 percent slope keeps the walk's flat speed within the
strength and friction limits; a weaker character or a slippery medium decelerates and falls through the ordinary
integration. The strength is a character capability, not a per-animation slope parameter.

The foot adapter does not author force. A level walk loop stays on a walkable incline because the profile strength
support carries the tangential gravity through the loaded stance; the rows keep authoring the gait. If the strength
or friction cannot pay the demand, the foot contact and row set cannot hide it and the body slides. The probe, anchor,
and tilt fix the contact geometry and the normal load, not the row set.

The endless trail window streams along the forward axis in both directions, so a downhill slide cannot leave the
kernel geometry. Its height depends only on that forward coordinate, so the lateral half-width is a wide half-space:
strafing, diagonal, and eight-way movement stay on the same slope or stair profile without a second streaming axis.
The slope grid is generated across the full lateral half-width, so its longitudinal lines do not stop at a narrow
center strip.
The slope ground-follow window spans more than one tick of the demo's fastest descent; a stair-sized window would
declare a fast slide airborne and freeze the vertical channel, which reads as a takeoff.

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
| --mode | physics (default), fused, animation | Select the layer |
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
| --width | pixels | Window and capture width; default 1280 |
| --height | pixels | Window and capture height; default 720 |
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
