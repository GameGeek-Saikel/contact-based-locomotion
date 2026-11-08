# UAL1 / UAL2 Asset Map

Both full libraries are CC0 1.0. They share the same 67-node humanoid skeleton,
so UAL2 clips can be merged into the UAL1 character by node name without
retargeting.

## Source files

| File | Clips | Size | Root motion |
|---|---:|---:|---|
| Demo/Assets/UniversalAnimationLibrary/UAL1.glb | 120 | 21.4 MB | no |
| Demo/Assets/UniversalAnimationLibrary/UAL1_RM.glb | 120 | 21.4 MB | yes |
| Demo/Assets/UniversalAnimationLibrary2/UAL2.glb | 134 | 20.7 MB | no |
| Demo/Assets/UniversalAnimationLibrary2/UAL2_RM.glb | 134 | 20.8 MB | yes |

The non-RM files are used for Motion Matching in-place clips. The _RM files
are kept for root-motion extraction, speed measurement and future cinematic
use.

## Directional coverage

### Walk - UAL2, 8 directions

Walk_Fwd_Loop, Walk_Fwd_L_Loop, Walk_Fwd_R_Loop, Walk_L_Loop, Walk_R_Loop,
Walk_Bwd_Loop, Walk_Bwd_L_Loop, Walk_Bwd_R_Loop.

The _RM variants have the same names in UAL2_RM.glb.

### Jog / Run - UAL1, 8 directions

Jog_Fwd_Loop, Jog_Fwd_L_Loop, Jog_Fwd_R_Loop, Jog_Left_Loop, Jog_Right_Loop,
Jog_Bwd_Loop, Jog_Bwd_L_Loop, Jog_Bwd_R_Loop.

In CBL, Jog is the **run** fallback: the Lab's Shift gait prefers Run_* assets,
then Jog_Fwd_Loop. UAL has no Jog start/stop clip, so the Lab uses the loop with
an acceleration ramp instead of inventing a transition.

Jog_Fwd_LeanL_Loop and Jog_Fwd_LeanR_Loop are lean variants, not extra
directions. Keep them out of the base 8-way set unless a lean layer is needed.

### Crouch - UAL1, 8 directions

Crouch_Fwd_Loop, Crouch_Fwd_L_Loop, Crouch_Fwd_R_Loop, Crouch_Left_Loop,
Crouch_Right_Loop, Crouch_Bwd_Loop, Crouch_Bwd_L_Loop, Crouch_Bwd_R_Loop.

### Sprint - forward only, separate from Run

Sprint_Loop, Sprint_Enter, Sprint_Exit. There is no native 8-way Sprint in
UAL1/UAL2, and CBL intentionally does not synthesize backward or sideways
sprint. Sprint is **not** the default Shift gait; the Lab's Shift state is Run
(Run_* / Jog). Sprint assets remain available for explicit A/B via
`--sprint-shield` and for future separate sprint input. If an asset pack
separates Run and Sprint, the Run_* clips win.

The Animation Lab keeps the authored forward clip and turns the body toward the
actual velocity at a shared sprint turn rate, so WASD direction changes become
an arc rather than a Turn90/Turn180 one-shot.

Sprint_Enter and Sprint_Exit are parsed but not played by default: their
wide start/stop stances put the knee about 0.15 m / 0.38 m laterally, while
Sprint_Loop stays near 0.006 m. Blending the Enter clip in from Walk produced a
visible bow-legged pose during the transition. The Lab uses Sprint_Loop with a
speed ramp over the Enter duration instead; one-shots remain available behind
`LabMoveConfig::UseSprintOneShots`.

Run assets are resolved independently: `Run_Start` / `Run_Loop` / `Run_Stop`
(aliases `Run_Enter`, `Run_Entry`, `Run_End`, `Run_Exit`) are played as authored if present.
A pack may therefore keep Run and Sprint as two separate sets without the Lab
accidentally using the sprint start/stop for running.

UAL1_RM/UAL2_RM also contain the three Sprint clips, but their baked root speed
is about 8.25 m/s (Sprint_Loop) versus the in-place stride estimate of 3.66
m/s. The Lab therefore keeps Walk/Turn on root motion under `--rm` but plays
Sprint in-place with input-driven movement, so the sprint does not run at
8 m/s or at 0.45x playback.

### Zombie - UAL2, 8 directions

Zombie_Walk_* and Zombie_Run_* each have eight directions. They are a separate
enemy locomotion set, not the player set.

## Existing transitions and one-shots

| Purpose | UAL1 | UAL2 |
|---|---|---|
| Turn 90 | Turn90_L, Turn90_R | - |
| Turn 180 | - | Turn180_L, Turn180_R |
| Sprint enter/exit | Sprint_Enter, Sprint_Exit | - |
| Crouch enter/exit | Crouch_Enter, Crouch_Exit | - |
| Slide | - | Slide_Start, Slide_Loop, Slide_Exit |
| Jump | Jump_Start, Jump_Loop, Jump_Land | NinjaJump_*, DoubleJump |
| Climb / parkour | Climb_*, Crawl_* | ClimbUp_1m, ClimbUp_2m, WallRun_*, StepUp, SafetyVault |
| Combat | sword, punch, pistol, spell | sword, bow, shield, melee |
| Interaction | farm, fish, sit, drive, pick up | farm, fish, mine, chop, bandage |

A full directional change matrix is not included in either library. CBL's
Motion Matching and inertialization handle direction changes at runtime; only
start/stop/pivot clips need explicit authoring or native one-shots.

## Turn asset convention

- UAL1/UAL2 non-RM `Turn90_L/R`, `Turn180_L/R`: `RootYawDelta = 0`, pelvis/body yaw constant, foot travel ≈ 0.25 m. They are **step-in-place** clips; the 90°/180° rotation must come from the controller.
- `UAL1_RM` / `UAL2_RM` turn clips: `RootYawDelta = ±90° / ±180°` and pelvis yaw follows. These are true root-motion turns.
- Animation Lab now merges the RM Turn90/180 clips, strips their root yaw from the pose, applies `RootYawDelta` to the character yaw, and disables foot-lock IK during Turn. The RM pose already carries the authored pivot; adding position IK made the support foot release/replant 9–26 times per turn and was the source of leg jitter.
- UAL root 是恒定 -90° X；pelvis net pitch 让 Walk/Turn 整身倾斜。Lab 在构建内存 DB 前对 Idle/Walk/Turn 的 pelvis 做直立校准，不改源 GLB。

## Runtime clip plan

The default character is UAL1.glb. UAL2.glb remains a read-only source library.
The animation Lab merges UAL2 clips into the UAL1 skeleton at runtime by node name,
builds a 42-clip Motion Matching database, and runs classic MM. It does not write
a supplement asset. By default the Lab uses in-place UAL1/UAL2 locomotion and
merges true RM Turn90/Turn180 clips from `UAL1_RM` / `UAL2_RM`: their root yaw is
stripped from the pose and applied through `RootYawDelta` at runtime.
`--rm` switches the primary locomotion to the _RM assets and additionally
consumes their horizontal root translation (root is stripped from the pose and
reapplied to the character). Run/Jog/Sprint are the exception: their RM root
speed does not match the in-place stride, so the Lab rewrites the gait frame
speed (Run/Jog/Sprint loops to 3.7 m/s, Enter/Exit to 0) and drives the gait
position from input instead of RootDelta. Walk and Turn keep consuming RM.

MotionAdapter.cpp clip sources:

- Walk: UAL2 native eight-way clips (merged at runtime); no procedural variants.
  The Lab now enables all eight native direction loops in the Motion Matching
  search by default, and the continuous blend uses the same eight loops at a
  shared normalized phase, so every 45° sector and every in-between stick angle
  has animation. The diagonal variants average 20°–45° body yaw and are tagged
  `Diagonal`; that body angle is the native tradeoff. Use `--no-diagonal` to
  compare against the old four-cardinal search, or `--no-continuous` for pure
  native eight-way hard cuts.
- Jog: UAL1 native eight-way.
- Crouch: UAL1 native eight-way.
- Run: Run_* if present, otherwise Jog_Fwd_Loop (UAL1); no UAL Jog start/stop.
- Sprint: UAL1 forward only (+ Enter/Exit); separate fallback, not the default Shift gait.
- Base actions: Idle, Jump, Roll, Swim, Crouch idle.

The removed AIAnimationLibrary supplement is not probed by CBLDemo anymore.

## Cleanup rules

1. Do not ship A_TPose; it is a bind-pose helper.
2. Do not double-load Walk_Loop and Walk_Fwd_Loop into the Motion Matching
   database. Keep UAL1 Walk_Loop for the legacy gait switch only; missing
   directions come from the runtime variants.
3. Use _Loop clips for loops, non-_Loop for one-shots.
4. Prefer non-RM clips for in-place DB entries. Use _RM only when extracting
   root motion.
5. Keep Jog_Fwd_LeanL/R out of the base direction set.
6. Keep Zombie_* out of the player DB.

## Reproduce the inventory

    python Build/tools/ual_inventory.py

Outputs:

- Build/out/dev/ual_inventory.json
- Build/out/dev/ual_inventory.md
## Test status

- CBLAnimationTests covers the Motion Matching runtime and remains the runtime
  regression target.
- CBLAnimationLabHeadlessSmoke drives real `TickLab()` frames and requires MM ready, at least one
  search, and actual displacement; CBLAnimationLabHeadlessStateMachine covers the fallback,
  CBLAnimationLabHeadlessFullScene covers `--scene full` and per-foot support tracing.
- CBLAnimationLabHeadlessCourse loads the animation-lab terrain course; CBLAnimationLabTerrainProbe
  drives every zone (wall, step-over, stairs, slopes, platform, beam) and asserts displacement,
  per-foot support planes and the walkable-slope gate.
- CBLAnimationLabMonkey simulates WASD + camera turns through the same TickLab path in MM mode;
  CBLAnimationLabMonkeyStateMachine does the same for the hard-switch fallback;
  CBLAnimationLabMonkeyRootMotion and CBLAnimationLabMonkeyCustomModel cover `--rm` and `--model`.
  They require Idle, the four cardinal Walk clips, all four turn clips, and actual displacement.
- CBLDemo --list-anims reads UAL1 directly; UAL2 stays available as a
  source-only library.
