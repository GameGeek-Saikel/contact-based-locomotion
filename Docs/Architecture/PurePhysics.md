# Pure physics

`CBLDemo --mode physics` is the supported product. It plays one UAL clip at a time, hands the
clip pose to the host, and lets the kernel own horizontal displacement. There is no target speed
and no animation-driven root motion in the body channel.

## Composition

| Part | Code | Role |
|---|---|---|
| Entry and CLI | `Demo/App/Main.cpp`, `Demo/App/PcmfLab/Visual/PcmfLabMain.cpp` | Select the layer, parse flags, run the fixed loop |
| Host loop | `Demo/App/PcmfLab/Pcml.cpp` | Intent, body reset, kernel step, pose override, foot slip |
| Clip playback | `Demo/App/PcmfLab/UalPreview.cpp`, `Demo/Animation/AnimationPlayer.cpp` | Load UAL, sample one clip, retarget to the kernel skeleton |
| Clip analysis | `Demo/Animation/ClipAnalysis.cpp` | Contact windows, plantedness curve, foot lift, stance reach |
| Ground probes | `Demo/App/PcmfLab/GroundContact.cpp` | Bone-anchored sole probes and plane grouping |
| Arbitration | `Demo/App/PcmfLab/ContactArbiter.h` | Turns probe evidence into support, swing-blocker, and preload roles |
| Grounding | `Demo/App/PcmfLab/ContactGrounding.cpp` | Anchors, body height, leg IK, stair treads, display targets |
| Contact force | `Demo/App/PcmfLab/ContactForce.cpp` | Projects the post-cone row onto the support plane |
| Host adapter | `Demo/Reference/Host/Backend`, `Demo/Reference/Host/Geometry` | Kernel contact evidence and scene geometry |
| Scene | `Demo/Kit`, `Demo/App/Showcase` | Flat, course, slope, and stairs; renderer and HUD |

## Startup

1. Load `UAL1.glb`, merge `UAL2` and `UAL_Expanded` by node name.
2. Build the retargeted kernel skeleton and the clip/primitive table.
3. Load `LocomotionProfile.toml` and `ProjectConfig.toml` through `DriveBankLoader`.
4. Validate the bank once and cache `BankPrevalidated`.
5. Read the analysis settings from `ProjectConfig.toml`.
6. Create the kernel-only loop. No PCMF field, backend, or coupling scheduler is initialized.

Clip analysis is lazy. The first selected clip is analyzed before its first tick; later
selections reuse the cached result. The physics loop does not analyze all 26 clips at startup.

## Tick

```text
1  sample the selected clip at the loop phase; build the visible pose
2  ensure the clip analysis and update the primitive's measured speed/velocity
3  if the clip was just analyzed, re-seed the entry velocity from its closed orbit
4  build the intent; advance the kernel body
   contact probes -> budget -> grounding -> drive step -> contact force
5  apply the bounded root correction, update sole slip, encode the pose
6  at display rate, blend the previous and current target and re-solve both legs
```

The body position is the kernel's. The visible pelvis root follows the kernel position plus the
accounted height and the pose correction. The clip's authored pelvis translation stays on the
skin; it does not move the body.

## Clip analysis

The analyzer samples the retargeted skeleton and measures:

- contact windows and a continuous plantedness curve per foot;
- foot lift and stance reach, used for the landing approach and the body height;
- loop entry speed and velocity from the closed orbit.

The host and the Studio share the analysis rules, so a per-clip diff is possible. The analysis
is data: the grounding stage consumes its schedule and measurements, not a clip-name branch.

## Contact grounding

The grounding stage owns the vertical channel of the visible character:

- It calibrates heel, toe, and toe-tip probes from the skinned sole at the A/T pose.
- It groups contacts into support planes and picks the plane nearest the sole.
- A stance boot is locked to a world anchor. The leg solve aims the ankle at the target and
  keeps the knee plane continuous.
- A free foot approaches its predicted landing. The clip schedule supplies the time, the authored
  sole supplies the world velocity, and the probe plane supplies the landing height.
- A stair stance uses the tread normal and the tread corridor. A fast gait uses the macro nosing
  plane so the pelvis does not sink a flight into the steps.
- Every clip uses the same foothold and contact-arbiter path on stairs. There is no clip-name or
  direction branch: diagonal and lateral travel still produce a real per-foot contact plan.
- A below-hip target projects an upward pole onto the horizontal plane before the solve. The
  audit reports the resulting fact as `kneeabove`.
- A ballistic flight integrates the host's vertical arc toward the next landing height. The
  kernel keeps the horizontal momentum.
- The last-resort pass re-queries the skinned foot box and lifts any boot that still ends a tick
  inside a surface.

### Knee plane

The two-bone solve leaves one degree of freedom: the rotation of the knee plane, or swivel
angle, about the hip--ankle axis. For hip `H`, ankle target `T`, thigh `a`, and shin `b`:

```text
u = normalize(T - H)
d = |T - H|
x = (a^2 - b^2 + d^2) / (2d)
r = sqrt(a^2 - x^2)
K = H + x u + r v
```

`v` is the unit bend direction on the circle around `u`. The solve reads `v` from three data
facts:

1. The authored knee hinge is the joint axis. It stays defined at full extension, where the knee
   offset `K - H` vanishes.
2. The authored knee offset corrects the hinge. Its weight ramps with the measured offset length
   instead of switching at a threshold.
3. The previous drawn side is the continuity fact. A hint on the far side of the leg is ignored,
   and the plane turns toward the remaining data at `MaxKneePlaneRateRadPerSec`.

The stair path samples the drawn side after the solve, not the authored pose, so the next tick
inherits the pose the player saw. This is the swivel-angle parameterization described by Tolani
et al. (2000), "Real-time inverse kinematics techniques for anthropomorphic limbs".

## Terrain

| Name | Geometry | Use |
|---|---|---|
| `flat` | Endless plane | Gait and contact checks |
| `slope` | Endless 18.26 degree slope | Ground-strength support and downhill governor |
| `stairs` | Endless 0.18 m treads | Stair grounding, macro plane, tread corridor |
| `course` | Finite mixed course | Edge fall and terrain transitions |

The infinite slope and stairs stream around the body. Their height depends only on the forward
coordinate, so lateral movement stays on the same profile. The render window is wider than the
kernel window and rebuilds after the body moves 16 m forward or 8 m backward.

## Flags

| Flag | Argument | Role |
|---|---|---|
| `--mode` | `physics`, `fused`, `animation`, `pcmf` | Select the layer; `physics` is supported |
| `--primitive` | index | Forced clip; 1 is `Walk_Fwd_Loop`, 0..25 is the showcase |
| `--terrain` | `flat`, `course`, `slope`, `stairs` | Start terrain |
| `--ground-medium` | index | Baked medium; 0 is the no-clip debug ground |
| `--headless` | - | Run without a window |
| `--frames` | count | Fixed frame count before exit |
| `--trace` | - | Per-tick trace |
| `--dump-clip-analysis` | path | Write the Studio `cbl.contact-analysis` document |
| `--dump-clip-motion` | - | Print measured speed, velocity, and closed-orbit seed |
| `--switch-frame`, `--switch-primitive` | tick, index | Switch clip mid-run |
| `--frame-cap` | Hz | Display cap; default 120, zero disables |
| `--screenshot` | path | Capture before exit |
| `--log-dir`, `--no-log`, `--log-level`, `--log-selftest` | | Session log control |

## Controls

| Input | Action |
|---|---|
| Panel | Select terrain, clip, and ground medium |
| T | Next terrain |
| R | Reset loop, window, and motion field |
| F1 | Toggle HUD |
| Ctrl+Q | Quit |

## Headless output

One summary line per run:

```text
pcml-headless frames=... terrain=... primitive=... anim=... clip=...
  body=(x, y, z) yaw=... speed=... phase=... contacts=... quality=...
```

The contact audit line adds the acceptance metrics (`clearance`, `hover`, `stuck`, `bootfloat`,
`lockslip`, `landinglatency`, `solestep`, `kneestep`, `kneeside`, `kneeabove`, `targetstep`,
`targetgap`, `bodystep`, `bodystall`, `stride`, `travel`, and `verdict`). A probe passes only
when its `verdict` is `pass`.

The knee-plane regression probe is `CBLDemoKneeContinuityStairsBackLeft`. It runs
`--terrain stairs --primitive 7 --frames 600` and gates `kneestep` and `kneeswaps` without
claiming the whole contact verdict for that clip.

## Limits

- The body is upright and yaw-only. The pure-physics layer does not claim general ragdoll physics.
- The clip pose is presentation. The kernel owns horizontal displacement; the host owns the
  vertical arc and the foot anchors.
- The knee-plane filter bounds how fast the plane turns. It does not change the foothold. A
  trailing boot held on an upper tread can still produce a deep high-knee pose; the audit reports
  it as `kneeabove`.
- The fused and animation layers share the binary but are not acceptance-tested.
