# Demo architecture

One executable, one fixed tick, three CBL layers. The internal reference labs are separate test entry points and are
not part of the CBL demo layers.

## Layers

| Layer | Entry | Body writer | Contact evidence | Field |
|---|---|---|---|---|
| Fused | --mode fused | Kernel drive step | Kernel contact and budget | Blended PCMF field sampled from UAL |
| Physics showcase | --mode physics | Kernel drive step | Clip contact windows and host probes | Field primitive table plus full showcase table; no PCMF field |
| PCMF-only | --mode animation | Host reference integrator | Previous report and synthetic ground | Blended field, manual or preset |

The three layers share Demo/App/PcmfLab/Pcml.*, the fixed tick, the terrain builder, the clip player, and the log.
The fused and animation layers share the UAL-sampled PCMF field; the physics layer builds the field primitive table
and the full showcase table, and no field. They differ in who advances the body and which evidence the query carries.

## One tick

    input -> intent -> directive -> contact -> resolve rows -> plants -> transition brake
          -> drive share -> cone -> gravity -> forced -> integrate -> slide -> facing -> write
          -> query -> predict -> animation -> report -> correct -> commit -> snapshot

The fused layer runs the full loop: the kernel writes the body, the PCMF proposes the next directive, and the
coupling predicts, corrects, and commits. The physics layer runs a reduced kernel-only tick: it builds the clip
player, the drive bank, and the detected contact windows, and steps the kernel body with the raw clip pose; the PCMF
solve, the scheduler, the plan, the anchors, and the pose correction stay off. The animation layer runs the field
with a host reference integrator and no kernel body.

## Body ownership

| Channel | Writer | Budget or evidence |
|---|---|---|
| Horizontal displacement | Kernel drive step | Contact rows, load, cone, transition brake |
| Pose | PCMF in fused/animation; raw clip in physics | Phase, contact plan, anchors, solve |
| Height | Support plan | Lift work and terrain query |
| Facing | Angular ledger | Turn rate and pivot rate |
| Collision | Collision and slide | Contact planes and the accounted slide |

The kernel is the only body writer. The animation layer never writes body state and never authors a force.

## Physics layer

The physics layer plays one animation at a time. A loop enters at the body-ground speed measured from the clip's
contact windows; a one-shot starts at rest. The PCMF field keeps 20 locomotion states; the showcase lists the 26
Studio clips under their full SourceClip names, adding the three remaining turn clips and the three Jog_Fwd_Enter
clips. The Expanded supplement loads with UAL1 and UAL2. The detected contact windows open and release the plants;
the kernel drive step owns displacement. The visible pose is the asset clip at its own clip time, with the authored
pelvis translation lifted by the retarget sole plane. The layer reports the kernel plants and a host lowest-sole slip.

## Files

| Path | Contents |
|---|---|
| Demo/App/Main.cpp | --mode dispatch; fused is the default |
| Demo/App/PcmfLab/Pcml.* | PCML loop, kernel and reference body, query, terrain, directive handoff |
| Demo/App/PcmfLab/UalPreview.* | UAL sampling, retarget, contact measure, visible skin |
| Demo/App/PcmfLab/Visual/PcmfLabMain.cpp | Window, HUD, panels, flags, logging |
| Demo/App/Showcase/TerrainWorld.* | Reference world and infinite window |
| Demo/Kit/ | Window, GL, render, scene, debug draw, log, config |
| Demo/Reference/Host/ | Reference geometry and host character |
| Demo/Reference/Pcmf/ | Procedural skeleton and field |
| Demo/Assets/ | UAL1, UAL2, and Expanded assets; bank sources under Config/ |

## Tests

| Suite | Arguments | Covers |
|---|---|---|
| CBLPcmfFusedHeadlessSmoke | --mode fused --headless --frames 90 --terrain course | Fused loop on the course |
| CBLUalPhysicsDefaultShowcase | --mode physics --headless --frames 90 | Default Walk_Fwd_Loop, full clip name |
| CBLUalPhysicsHeadlessSmoke | --mode physics --headless --frames 90 --terrain stairs | Kernel step on stairs |
| CBLPcmfAnimationHeadlessSmoke | --mode animation --headless --frames 90 --terrain course | Field loop without a kernel body |
| CBLDemoAnimationField | --mode animation --headless --frames 180 --terrain flat | Pose matching and field |
| CBLPcmfInfiniteStairs | --mode physics --headless --frames 120 --terrain stairs | Infinite stair window |
| CBLUalRetargetAlign | --mode pcmf --headless --frames 120 --align-limit 0.05 | UAL and PCMF share one pose |
| CBLDemoLogSelfTest | --mode physics --headless --frames 60 --terrain flat --log-dir BUILD/logs-test --log-selftest | Three session files |
| CBLDemoBankLoad | --mode physics --headless --frames 30 --terrain flat --drive-bank REPO/Demo/Assets/Config | The profile and project config load and reach the kernel |
| CBLPcmlTests | unit suite | Body ownership, directive causality, lease, anchors, debt, determinism |

Three fused demo probes are current known failures: terrain, prediction track, and run steer. See
[Known failures](../Testing/KnownFailures.md).

## Assets and third parties

The demo uses the UAL1, UAL2, and Expanded assets under Demo/Assets; they are CC0 and are not an animation-quality
claim. SDL3, glad, glm, cgltf, stb, and Dear ImGui are third-party libraries under Demo/Kit. See
[Borrowed components](../Reference/BorrowedComponents.md).
