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

In CBL, Jog **is the run set** for UAL: all eight `Jog_*_Loop` clips are manually
bound in the Lab's Run blend and Shift uses the continuous 8-way layer. UAL has
no Jog start/stop clip, so the Lab uses the loops with an acceleration ramp
instead of inventing a transition.

Jog_Fwd_LeanL_Loop and Jog_Fwd_LeanR_Loop are lean variants, not extra
directions. They stay out of the base 8-way set. CBL loads them as a separate
Turn-in-Place layer (tags `LeanLeft` / `LeanRight`, excluded from the search):
when the camera turn demand exceeds the leg traction, the runtime samples them at
the current locomotion phase and blends them into the 8-way pose. Pure WASD turns
never trigger the layer.

### Crouch - UAL1, 8 directions

Crouch_Fwd_Loop, Crouch_Fwd_L_Loop, Crouch_Fwd_R_Loop, Crouch_Left_Loop,
Crouch_Right_Loop, Crouch_Bwd_Loop, Crouch_Bwd_L_Loop, Crouch_Bwd_R_Loop.

### Sprint - forward only, separate from Run

Sprint_Loop, Sprint_Enter, Sprint_Exit exist in the source library but are
**removed from Animation Lab's database and playback path**; Shift is Run/Jog.
There is no native 8-way Sprint, and CBL intentionally does not synthesize
backward or sideways sprint. The source GLBs are kept because they are shared
CC0 assets; deleting files is a separate decision.

The Animation Lab does not load Sprint; its Shift gait is Run/Jog. Do not use
Sprint_Enter/Sprint_Exit as run transitions: they are sprint assets, not run
assets.

Run assets are bound manually, not discovered by name: `Run_Start` /
`Run_Loop` / `Run_Stop` (aliases `Run_Enter`, `Run_Entry`, `Run_End`,
`Run_Exit`) are played as authored if present. Duplicate clip names are
resolved by the explicit binding/source, never by the first name match.

UAL1_RM/UAL2_RM also contain the three Sprint clips, but their baked root speed
was about 8.25 m/s for Sprint. Sprint is no longer loaded by the Lab. Run/Jog
keeps Walk/Turn on root motion under `--rm` but plays the Jog loops in-place
with input-driven movement, so run speed comes from the manual run gait, not
from the RM root.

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
builds the Motion Matching database (Sprint clips are not loaded), and runs classic MM. It does not write
a supplement asset. By default the Lab uses in-place UAL1/UAL2 locomotion and
merges true RM Turn90/Turn180 clips from `UAL1_RM` / `UAL2_RM`: their root yaw is
stripped from the pose and applied through `RootYawDelta` at runtime.
`--rm` switches the primary locomotion to the _RM assets and additionally
consumes their horizontal root translation (root is stripped from the pose and
reapplied to the character). Run/Jog is the exception: the RM root speed does
not match the in-place stride, so the Lab rewrites the gait frame speed (Run/Jog
loops to 2.8 m/s, Enter/Exit to 0) and drives the gait position from input
instead of RootDelta. Walk and Turn keep consuming RM. Sprint assets are not
loaded by the Lab.

MotionAdapter.cpp clip sources:

- Turn-in-Place: UAL1 Jog_Fwd_LeanL/R loops, bound to the run blend's lean slots
  (`LocomotionBlendConfig.LeanClipIndices`), never selected by the search. The supporting
  foot is held by the display-layer pivot lock while the camera turns (anchored on the
  landing tick, weight 0.90, 0.22 m break). A camera turn while sprinting keeps the speed
  and steers the body/velocity at `RunCameraTurnRateRadPerSec`; a sprint keyboard turn
  (Shift+W then A/D) uses the same Lean steering without the pivot anchor. The Lean loops
  are the turn animation for both paths.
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
- Run: UAL1 native eight-way Jog loops, manually bound to the continuous 8-way Run blend; no UAL Jog start/stop.
- Sprint: removed from the Animation Lab database/playback; source GLBs remain for reference.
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
5. Keep Jog_Fwd_LeanL/R out of the base direction set; they are only sampled by
   the Turn-in-Place blend.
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
  search, and actual displacement; CBLAnimationLabHeadlessFullScene covers `--scene full` and
  per-foot support tracing.
- CBLAnimationLabHeadlessCourse loads the animation-lab terrain course; CBLAnimationLabTerrainProbe
  drives every zone (wall, step-over, stairs, slopes, platform, beam) and asserts displacement,
  per-foot support planes and the walkable-slope gate.
- CBLAnimationLabMonkey simulates WASD + camera turns through the same TickLab path in MM mode;
  CBLAnimationLabMonkeyRootMotion and CBLAnimationLabMonkeyCustomModel cover `--rm` and `--model`.
  They require Idle, the four cardinal Walk clips, all four turn clips, and actual displacement.
- CBLDemo 直接读取 UAL1 资产；UAL2 保持 source-only 库。

## 生成的补充包：`UAL_JogEntry.glb`

UAL1 没有 `Jog_Enter`。补充包在独立目录 `Demo/Assets/JogEntrySupplement/`，与 UAL 的
RM 约定一致，两份文件各含三个片段：

- `Jog_Enter`：前后向起跑；
- `Jog_Fwd_L_Enter` / `Jog_Fwd_R_Enter`：±45° 对角起跑，各自向对应对角循环收敛；
- `UAL_JogEntry.glb` 原地（root 位移 0），`UAL_JogEntry_RM.glb` 带 root motion，
  `--rm` 时加载。

生成方式：采样 `Sprint_Enter`（首帧与前 0.2 s 双脚着地），对每个目标循环做世界空间
对齐与相位混合，末段收敛到该循环首帧；三个片段在数据库中注册为 `NativeActionClips`，
只在 `Sprint.Phase::Enter` 被钉选，Walk 已经在动时不播（直接 MM 过渡到 Jog）。
起跑中途加 A/D 会按当前相对时间切换到对应方向的 Enter。

对齐只改**偏航**：逐帧把 Sprint_Enter 的整身姿态绕世界 Y 旋转，使骨盆朝向恒为目标
循环首帧的偏航，同时保留 authored 的俯仰与侧倾。旧实现把骨盆朝向钉成目标 Loop 第 0
帧的**完整**旋转：Jog 循环首帧含约 5.5° 的步态侧倾，这份侧倾被写进本来直立的
Sprint_Enter，起跑第一帧整身右倾（`--enter-probe` 实测 5.2°，现为 0.0°）。root motion
的骨盆水平位移也按同一逐帧偏航旋转，写入时不再做第二次旋转。

生成器：`Tools/GenerateJogEntry.py`；蓄力期间 `WindupHold` 清零物理速度/接触表面速度/
动画播种；不做 `Jog_Exit`。
