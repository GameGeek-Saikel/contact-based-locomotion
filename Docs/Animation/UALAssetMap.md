# UAL asset map

Both libraries are CC0 1.0. They share the same 67-node humanoid skeleton, so
UAL2 clips can merge into the UAL1 character by node name without retargeting.

## Source files

| File | Clips | Size | Root motion |
|---|---:|---:|---|
| `Demo/Assets/UniversalAnimationLibrary/UAL1.glb` | 120 | 21.4 MB | no |
| `Demo/Assets/UniversalAnimationLibrary/UAL1_RM.glb` | 120 | 21.4 MB | yes |
| `Demo/Assets/UniversalAnimationLibrary2/UAL2.glb` | 134 | 20.7 MB | no |
| `Demo/Assets/UniversalAnimationLibrary2/UAL2_RM.glb` | 134 | 20.8 MB | yes |

The non-RM files provide in-place clips for Motion Matching. The `_RM` files
keep root motion for extraction and speed measurement.

## Directional coverage

### Walk: UAL2, eight directions

`Walk_Fwd_Loop`, `Walk_Fwd_L_Loop`, `Walk_Fwd_R_Loop`, `Walk_L_Loop`,
`Walk_R_Loop`, `Walk_Bwd_Loop`, `Walk_Bwd_L_Loop`, `Walk_Bwd_R_Loop`.

The `_RM` variants use the same names in `UAL2_RM.glb`.

### Jog and run: UAL1, eight directions

`Jog_Fwd_Loop`, `Jog_Fwd_L_Loop`, `Jog_Fwd_R_Loop`, `Jog_Left_Loop`,
`Jog_Right_Loop`, `Jog_Bwd_Loop`, `Jog_Bwd_L_Loop`, `Jog_Bwd_R_Loop`.

CBL uses the UAL Jog clips as its run set. All eight `Jog_*_Loop` clips are
bound manually in the Lab's Run blend, and Shift uses the continuous eight-way
layer. UAL has no Jog start or stop clip, so the Lab uses the loops with an
acceleration ramp instead of inventing a transition.

`Jog_Fwd_LeanL_Loop` and `Jog_Fwd_LeanR_Loop` are lean variants, not extra
directions. They stay out of the base eight-way set. CBL loads them as a
separate turn-in-place layer (tags `LeanLeft` and `LeanRight`, excluded from
the search). When the camera turn demand exceeds the leg traction, the runtime
samples them at the current locomotion phase and blends them into the eight-way
pose. WASD turns alone never trigger the layer.

### Crouch: UAL1, eight directions

`Crouch_Fwd_Loop`, `Crouch_Fwd_L_Loop`, `Crouch_Fwd_R_Loop`,
`Crouch_Left_Loop`, `Crouch_Right_Loop`, `Crouch_Bwd_Loop`,
`Crouch_Bwd_L_Loop`, `Crouch_Bwd_R_Loop`.

### Sprint: forward only

`Sprint_Loop`, `Sprint_Enter`, and `Sprint_Exit` exist in the source library.
The Animation Lab does not load them; its Shift gait is Run/Jog. There is no
native eight-way Sprint, and CBL does not synthesize backward or sideways
sprint. The source GLBs remain committed as shared CC0 assets.

The Lab does not use `Sprint_Enter` or `Sprint_Exit` as run transitions. They
are sprint assets, not run assets.

Run assets are bound manually, not discovered by name. `Run_Start`,
`Run_Loop`, and `Run_Stop` (aliases `Run_Enter`, `Run_Entry`, `Run_End`,
`Run_Exit`) play as authored when present. An explicit binding resolves
duplicate clip names, never the first name match.

`UAL1_RM` and `UAL2_RM` also contain the three Sprint clips, with a baked root
speed of about 8.25 m/s. The Lab does not load Sprint. Under `--rm`, Walk and
Turn use root motion, but Run/Jog plays in place with input-driven movement, so
run speed comes from the manual run gait, not from the RM root.

### Zombie: UAL2, eight directions

`Zombie_Walk_*` and `Zombie_Run_*` each have eight directions. They are a
separate enemy locomotion set, not the player set.

## Transitions and one-shots

| Purpose | UAL1 | UAL2 |
|---|---|---|
| Turn 90 | `Turn90_L`, `Turn90_R` | - |
| Turn 180 | - | `Turn180_L`, `Turn180_R` |
| Sprint enter/exit | `Sprint_Enter`, `Sprint_Exit` | - |
| Crouch enter/exit | `Crouch_Enter`, `Crouch_Exit` | - |
| Slide | - | `Slide_Start`, `Slide_Loop`, `Slide_Exit` |
| Jump | `Jump_Start`, `Jump_Loop`, `Jump_Land` | `NinjaJump_*`, `DoubleJump` |
| Climb and parkour | `Climb_*`, `Crawl_*` | `ClimbUp_1m`, `ClimbUp_2m`, `WallRun_*`, `StepUp`, `SafetyVault` |
| Combat | sword, punch, pistol, spell | sword, bow, shield, melee |
| Interaction | farm, fish, sit, drive, pick up | farm, fish, mine, chop, bandage |

A full directional change matrix is not included in either library. CBL's
Motion Matching and inertialization handle direction changes at runtime. Only
start, stop, and pivot clips need explicit authoring or native one-shots.

## Turn assets

- UAL1/UAL2 non-RM `Turn90_L/R` and `Turn180_L/R`: `RootYawDelta = 0`,
  pelvis and body yaw constant, foot travel about 0.25 m. These are
  step-in-place clips; the controller supplies the 90° or 180° rotation.
- `UAL1_RM` and `UAL2_RM` turn clips: `RootYawDelta = ±90°` or `±180°`, and
  the pelvis yaw follows. These are true root-motion turns.
- The Animation Lab merges the RM Turn90/180 clips, strips their root yaw from
  the pose, applies `RootYawDelta` to the character yaw, and disables foot-lock
  IK during Turn. The RM pose already carries the authored pivot. Position IK on
  top of it releases and replants the support foot, which causes leg jitter.
- UAL root rotation is a constant -90° about X, and the pelvis net pitch tilts
  the whole body during Walk and Turn. Before building the in-memory database,
  the Lab uprights the pelvis for Idle, Walk, and Turn without modifying the
  source GLB.

## Runtime clip plan

The default character is `UAL1.glb`. `UAL2.glb` is a read-only source library.
At runtime the Animation Lab merges UAL2 clips into the UAL1 skeleton by node
name, builds the Motion Matching database without Sprint clips, and runs classic
Motion Matching. It does not write a supplement asset.

By default the Lab uses in-place UAL1/UAL2 locomotion and merges true RM
Turn90/Turn180 clips from `UAL1_RM` and `UAL2_RM`. Their root yaw is stripped
from the pose and applied through `RootYawDelta`.

`--rm` switches the primary locomotion to the `_RM` assets and consumes their
horizontal root translation: the root is stripped from the pose and reapplied to
the character. Run/Jog is the exception. The RM root speed does not match the
in-place stride, so the Lab rewrites the gait frame speed (Run/Jog loops to
2.8 m/s, Enter/Exit to 0) and drives gait position from input instead of
`RootDelta`. Walk and Turn keep consuming RM. Sprint assets are not loaded.

`MotionAdapter.cpp` clip sources:

- Turn-in-place: UAL1 `Jog_Fwd_LeanL/R` loops, bound to the run blend's lean
  slots (`LocomotionBlendConfig.LeanClipIndices`) and never selected by the
  search. The display-layer pivot lock holds the support foot while the camera
  turns (anchored on the landing tick, weight 0.90, break distance 0.22 m). A
  camera turn while sprinting keeps the speed and steers the body and velocity
  at `RunCameraTurnRateRadPerSec`. A sprint keyboard turn (Shift+W, then A/D)
  uses the same Lean steering without the pivot anchor. The Lean loops are the
  turn animation for both paths.
- Walk: UAL2 native eight-way clips, merged at runtime. The eight native
  direction loops are enabled in the Motion Matching search by default, and the
  continuous blend uses the same eight loops at a shared normalized phase, so
  every 45° sector and every in-between stick angle has animation. The diagonal
  variants average 20°–45° body yaw and are tagged `Diagonal`. Use
  `--no-diagonal` to compare with the four-cardinal search, or
  `--no-continuous` for hard cuts between native eight-way clips.
- Jog: UAL1 native eight-way.
- Crouch: UAL1 native eight-way.
- Run: UAL1 native eight-way Jog loops, manually bound to the continuous
  eight-way Run blend. UAL has no Jog start or stop.
- Sprint: not loaded by the Animation Lab. The source GLBs remain.
- Base actions: Idle, Jump, Roll, Swim, Crouch idle.

## Cleanup rules

1. Do not ship `A_TPose`. It is a bind-pose helper.
2. Do not load both `Walk_Loop` and `Walk_Fwd_Loop` into the Motion Matching
   database. For a custom model that only has `Walk_Loop`, `MotionAdapter`
   registers it as `Walk_Fwd_Loop`.
3. Use `_Loop` clips for loops and non-`_Loop` clips for one-shots.
4. Prefer non-RM clips for in-place database entries. Use `_RM` only to extract
   root motion.
5. Keep `Jog_Fwd_LeanL/R` out of the base direction set. Only the turn-in-place
   blend samples them.
6. Keep `Zombie_*` out of the player database.

## Reproduce the inventory

```bash
python Build/tools/ual_inventory.py
```

Outputs:

- `Build/out/dev/ual_inventory.json`
- `Build/out/dev/ual_inventory.md`

## Jog entry supplement

UAL1 has no `Jog_Enter` clip. The supplement lives in
`Demo/Assets/JogEntrySupplement/` and follows the UAL root-motion convention.
Both files are pre-generated and committed.

Each file contains three clips:

- `Jog_Enter`: forward and backward start.
- `Jog_Fwd_L_Enter` and `Jog_Fwd_R_Enter`: ±45° diagonal starts. Each
  converges to its diagonal loop.

`UAL_JogEntry.glb` is in place, with zero root displacement.
`UAL_JogEntry_RM.glb` carries root motion and loads under `--rm`.

The three clips register as `NativeActionClips` and are pinned only during
`Sprint.Phase::Enter`. The runtime does not play them when Walk is already
moving. It transitions directly to Jog through Motion Matching. Pressing A or D
during a start switches to the matching diagonal Enter at the current relative
time.

During windup, `WindupHold` clears physical velocity, contact surface velocity,
and animation seeding. There is no `Jog_Exit`.
