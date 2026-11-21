# Demo architecture

## Three showcase layers

`CBLDemo` is one executable. The three rewritten layers share the host kit, assets,
and fixed tick; they differ in who owns displacement and which animation source is
active.

| Layer | Entry | Body owner | Animation | Dependencies |
|---|---|---|---|---|
| Demo body | `CBLDemo --mode fused` (default) | kernel host character | blended PCMF field | Kernel + Coupling + PCMF + Host |
| Pure physics | `CBLDemo --mode physics` | kernel host character | one forced UAL animation, auto-played | Kernel + Host + Coupling + PCMF |
| Pure animation | `CBLDemo --mode animation` | host reference integrator | PCMF field: manual 8-way/strafe, top-k pose matching, blending/transitions | Coupling + PCMF |

All three layers call the same `Demo/App/PcmfLab` PCML loop. Layer 3 is the
complete PCMF motion-field layer (no kernel body): manual 8-way/strafe movement,
top-k pose matching and field blending/transitions. The `pcmf` alias selects the
same layer.

The borrowed reference labs are not demo modes. They remain internal test entry
points (`--mode internal-reference`, `--mode internal-reference-animation`,
`--mode internal-capsule`);
`App/Main.cpp` exposes only `fused`, `physics`, and `animation` to the launcher.

The concrete biped skeleton/field and the demo host character are reference data,
not kernel code: `Demo/Reference/Pcmf/`, `Demo/Reference/Host/`, and
`Demo/Reference/Animation/`. The PCMF backend accepts a caller-built field. The
showcase field is sampled from the real UAL clips in
`Demo/App/PcmfLab/UalPreview.*`; that adapter also owns the UAL retarget, so the
visible skin and the PCMF FK share one pose.

## Showcase loop order

```text
tick N
  1. scheduler.BeginTick(N)          resolve tick kind and applied plan
  2. kernel step or reference step   body owner advances once
  3. build motion query              kernel support/contact evidence or synthetic supports
  4. scheduler.Predict               predicted contact channels
  5. PCMF.Evaluate                   pose, phase, anchors, report, plan draft
  6. scheduler.Reconcile             bounded correction, debt, holes
  7. CommitPlan / CarryLease         coupling is the only plan writer
  8. apply root correction + FK      visible pose; body is never written by PCMF
```

The kernel path forwards PCMF foot probes into the host backend, which owns
canonical state, contacts, support, and per-foot loads. The reference path
integrates the body and synthesizes flat/course supports. The HUD reads the same
query/report/ledger for all layers.

## Borrowed fused reference frame order


```text
tick N
  1. InputCapture        key/stick sampling, camera frame, keyboard debounce (host L0–L1)
  1b. InputMerge         MergeInputSnapshot: radial dead zone, normalization, quantization
  1c. Intent             MotionIntent: kernel-space unit direction, requested speed, Sprint button
  1d. Authority          Arbitrate(locomotion, brake): priority then act id; per-tick speed cap
  2. Gait                intent stride speed, integrated independently of body speed
  3. Stance              previous tick's per-foot stance (reference pipeline; 1-tick latch)
  4. Force               contact budget -> T/R/F_slip/F_body; a_body caps the requested acceleration
  5. Kernel.Step         contact budget, friction cone, energy projection, collide-and-slide
  5b. GroundFollow       standable surfaces and low obstacles do not block; sweep then snap to support
  6. Sync                kernel state -> LabMoveState
  7. Animation           MotionQuery (kernel support plane, intent speed) -> MM -> pose
  8. Coupling            query + report -> CouplingScheduler: latch, root residual, pose offset, height request
  8b. Gait               MotionReport -> uplink whitelist snapshot (ProjectGaitState), single-slot latch
  9. PoseAdjust          bounded pose offset into the display root; release foot locks on invalid anchors
 10. FootGrounding       display-layer slope/step correction, soft foot attach, body height demand
 11. ContactSample       per-foot stance, slip ratio, slip and resistance fractions
 12. ProbeOffsets        display pose -> next tick's toe/heel probe offsets and surface velocity
```

The kernel writes the body state first. Animation reads the same tick's state and
the previous tick's contact, matching
[FramePipeline](../Architecture/FramePipeline.md). Input handling is split by
input pipeline: sampling, debounce, and camera-frame conversion are host duties (L0–L1);
merging and quantization use `Locomotion::MergeInputSnapshot` (L4); intent uses
`MotionIntent` (L2). The host keeps only movement flags that the kernel intent
does not express, such as "movement requested" and "in a brake hold".

The uplink whitelist snapshot is the single source for stance: kernel contact plus
snapshot phase decide `Stance`. Slip statistics, surface velocity, and drive gating
all read it. The authority layer has two acts in the reference implementation:
`locomotion` (Normal, `VMax` = target speed) and `brake` (High, `VMax = 0`,
entered only for non-fore/aft reversals such as A↔D). Both set
`LinearOwner = ActId` and coexist; `Arbitrate` orders brake first, and the tick's
speed cap is the first authorized `VMax`. W↔S reverse is "accelerate in the new
direction" and does not submit a brake act.

## Displacement layer

`Demo/App/AnimationLab/Lab/LabKernel.*` is the only host-side module that talks to
the contact kernel.

| Step | Implementation |
|---|---|
| World assembly | `SceneCollision` -> `ReferenceWorld` (ground regions, boxes, triangles) plus the surface table (SurfaceId -> μ_s/μ_k/ρ) |
| Foot probes | `Demo/Animation/FootProbeFit` fits toe/heel boxes from the skinned mesh; `BuildDemoStandProbes` assembles the stand set |
| Stance | Kernel contact and the frame's Support annotation (the continuous layer uses weighted phase from four clips); `HasSupport` means a surface exists, not that the foot is loaded |
| Force split | Flat: per contact `T = min(F_req, μ_s·N)` or `μ_k·N`; `R = ρ·N`; `F_body = max(0, T−R)`; `F_slip = F_req−T`. Slope (normal/tangential split): `n` is the body support normal, `t` is the horizontal intent projected onto the tangent plane, servo target is slope speed with `a_t = a_servo + g·t_z`; request capped by `0.98·μ_s·ΣN/m`, then per point by `μ_s·N_k`. Unloaded contact shares transfer to the stance foot (up to 4×). Step transitions apply feed-forward only |
| Leg brake μ_b | Active drive follows the combined velocity error; the reverse component is limited by `μ_k·N`. `Intent.Braking`, a velocity-direction error >0.35 rad, or reverse/collision braking adds a forced impulse along the old velocity at `μ_b·N` (`BrakeCoefficient=0.70`), capped by the speed this tick can remove |
| Speed servo | Proportional plus dead zone (0.18 s response, 0.02 m/s dead zone); requested speed is open-loop `wish × GaitSpeed` in kernel mode |
| Ground follow | Body height comes from the support plane, not the capsule sphere. Standable faces and low obstacles do not block horizontal movement. After the horizontal sweep, a probe between `MaxStepHeight` up and `MaxStepHeight + 0.45 m` down puts the body envelope on the support face in the same frame. A step beyond one stair height is treated as airborne and handed to gravity. On contact, absorb the normal velocity with `v ← v − min(0, v·n)·n`, keep tangential speed, and record lift work as `m·g·Δh`. A ramp face above the sole by more than one step rejects the horizontal move and clears horizontal speed |
| Vertical projection (ground follow off) | The capsule is the containment shape; without contact points, gravity accumulates Z velocity while the position is held by the envelope. Project vertical velocity onto the ground when the capsule is grounded; keep gravity when actually airborne. This removes the false landing impulse that could consume 3–4 m/s of horizontal speed in one frame |
| Blocked gate | `Blocked` is driven only by a real horizontal collision (`ResolveHorizontalCollisions` returns true), and requires speed <0.20 m/s before forcing Idle. Fused mode does not run scene horizontal resolution and passes false |
| Drive gating | No drive before the first stance foot. The first stance foot gets full contact allocation, not a wind-up-scaled fraction. Impulses go only to `Stance` probes; swing feet do not push. Stride-driven Run/Jog skips the wind-up |
| Direction input | Digital direction is debounced in the control frame: a pressed change is immediate; a release-driven candidate must hold 40 ms; the last direction is kept for 100 ms after release. Fused mode uses this; the animation subset keeps raw input |
| Reversals | Reverse input enters a zero-request brake hold: 0.10 s walking, 0.30 s running. The hold extends by 0.05 s per tick while speed >1.5 m/s and the old velocity opposes the new wish. Only a turn-around (>150°) temporarily plays Walk; 90°–135° keyboard turns keep Jog and steer |
| Turn-in-place | Run camera turns use a Lean lead at `RunCameraTurnRateRadPerSec` (2.5 rad/s) without reducing speed. The kernel rotates horizontal velocity with body yaw, and `Jog_Fwd_LeanL/R` supplies the pose. The support-foot pivot anchors on the landing tick (weight 0.90, break distance 0.22 m) for forward turns only; keyboard turns do not anchor |
| Per-leg force | Each contact point computes `T_k/R_k/F_body,k` from its `N_k` share; `LabFootContact.BodyForceNewtons` exposes each leg's net drive |
| Target speed | Each direction clip has its own authored speed: Walk from peak-to-peak foot travel over the period (strafe 0.58, forward 1.07 m/s); Run/Jog from the median sole speed during stance (forward ≈5.5, backward ≈4.7, diagonal back ≈3.6, strafe ≈2.6/3.0 m/s) |
| Foot phase | The continuous layer reports the phase blended from four clips with the same Catmull-Rom weights, so the kernel stance gate, slip-ratio denominator, and playback alignment see the same foot |
| Playback | Walk uses `bodySpeed / authored` with `PlaybackAlign` (0.80–1.35, support-foot speed, 3/s low-pass). Run/Jog uses `MotionQuery.PlaybackRateOverride = 1.0`; slope cruising stays 1× and only the run start segment is retimed. A reverse brake hold hands playback to distance matching. On slopes, Walk playback uses actual horizontal speed, not `GaitSpeed` |
| Surface speed | Stance probes write requested velocity; swing probes write body velocity (zero when no request), so a foot that has not settled is not carried by the conveyor. This also prevents the first landing frame from being stopped by static ground |
| Query trajectory | Uses intent velocity, not body or requested velocity. WASD changes go straight to the new wish; camera turns produce a target-driven arc that becomes straight after alignment |
| Foot lock | Off by default in the fused demo; it turns residual into leg stretch instead of removing the cause |
| Slip gate | Per plant, the horizontal distance from the current lowest sole contact point to the anchor first recorded when that point is within 12 mm of the support plane, 45 mm per-leg reference. Landing grace is two ticks; a one-tick displacement above 0.30 m counts as a teleport, and a toe/heel roll re-anchors without counting. The force cut and governor read this distance; the radial rate and sole world velocity are diagnostic. Code distance divided by support-foot animation travel (±5% per second) is a separate consistency gate; see [Foot slip metric](../Architecture/SlipMetric.md) |
| Coupling ledger | `Demo/Reference/Bridge/MotionCoupling` converts the query and report. `CouplingScheduler` applies the current one-tick latch (target prediction in [Latency](../Architecture/Latency.md)) and reconciles the root residual. In-place clips reconcile by distance curve (horizontal only); root-motion clips reconcile by root delta. Pose offsets write the display root; `ReleaseFootLocks` clears anchors |

Support readout: the Lab sets `SupportProbeRangeRaw` to 0 and takes support point,
normal, material, and slope from kernel contact through
`MergeKernelSupportContact`. Each foot does one contact query instead of an extra
downward sweep.

## Surface materials

Materials store only a `SurfaceId`; values live in one global table.
`SceneCollision::FrictionOf`, `KineticFrictionOf`, and `ResistanceOf` are three
columns of that table.

| SurfaceId | Surface | μ_s | μ_k | ρ |
|---|---|---|---|---|
| 0 | Asphalt | 0.90 | 0.72 | 0.00 |
| 1 | Wet grass | 0.55 | 0.44 | 0.03 |
| 2 | Sand | 0.40 | 0.32 | 0.15 |
| 3 | Ice | 0.12 | 0.10 | 0.00 |
| 4/5 | Structure/obstacle | 0.90 | 0.72 | 0.00 |

`μ_k = 0.8·μ_s` is the global rule; ice is listed separately. ρ is the share of
unit weight consumed by plowing and adhesion and therefore unavailable to
accelerate the body.

## Source layout

```text
Demo/
├─ Kit/         shared host support (CBLDemoKit): window, GL wrapper, render, scene, debug draw, shaders
├─ Animation/   host animation adapters (AnimationPlayer, MotionAdapter, FootProbeFit)
├─ Reference/   borrowed Motion Matching/foot-lock/grounding runtime + kernel coupling bridge
├─ Asset/       glTF loading (GltfLoader, GltfAsset, SkinnedVertex)
├─ App/
│  ├─ Main.cpp       --mode dispatch; fused is the default
│  ├─ Modes.h        mode entry declarations
│  ├─ AnimationLab/
│  │  ├─ Lab/        state, metrics, movement, animation, query, kernel displacement, tuning, probes, recording
│  │  └─ Visual/     window, render, command line, asset loading, debug panel, interactive loop
│  ├─ PcmfLab/       PCML loop (Pcml.*), UAL sampling/retarget (UalPreview.*), and
│  │                 the fused / pure-physics / pure-animation showcase UI
│  └─ PhysicsLab/    capsule-only reference subset (Visual + headless CLI)
└─ Assets/    UAL1/UAL2 and Jog entry supplement (CC0)
```

Include roots:

| Header kind | Include root | Form |
|---|---|---|
| Published libraries | Repository root | `<Cbl/...>`, `<Animation/...>`, `<Bridge/...>` |
| Shared host support | Repository root | `<Demo/Kit/...>`, `<Demo/Animation/...>`, `<Demo/Asset/...>` |
| Host adapters | Repository root | `<Demo/Reference/Host/Backend/...>`, `<Demo/Reference/Host/Geometry/...>` |
| Executable-private headers | `Demo/App` (target-private) | `<AnimationLab/Lab/...>`, `<PhysicsLab/Core/...>` |

## Animation lab layering

| File | Responsibility |
|---|---|
| `Lab/LabState.h` | `LabApp`, `LabSettings`, movement and clip state, `LabKernelState` |
| `Lab/LabInternal.h` | Internal declarations for the tick and shared helpers |
| `Lab/LabMovement.cpp` | Input intent, displacement authority dispatch (kernel or input integration), spawn snap |
| `Lab/LabKernel.*` | Kernel displacement: world assembly, foot probes, grounding gate, material friction, slip measurement |
| `Lab/LabQuery.cpp` | `MotionQuery` assembly, kernel support plane, trajectory prediction, per-tick MM advance |
| `Lab/LabAnimation.cpp` | Animation set resolution, facing control, pivot and secondary-anchor policy; anchors and IK use `Animation::FootAnchorLock` |
| `Lab/LabTick.cpp` | Movement/animation configuration, continuous layer setup, the single `TickLab()` entry |
| `Lab/LabFootGrounding.*` | Adapter that connects `SceneCollision` vertical queries to `Demo/Reference/Animation/FootGrounding`; the algorithm has one implementation |
| `Lab/LabProbes*.cpp` | Headless probes with the uniform `bool(LabApp&, const Options&)` signature |
| `Lab/LabProbesContact.cpp` | Fused displacement gate: grounding, terrain friction, foot slip |
| `Lab/LabRecording.cpp` | Streaming CSV, replay, self-check |
| `Lab/LabTuning.*` | Per-clip per-leg drive overrides, connectivity filter, clip names; no kernel dependency |
| `Lab/LabDebugControls.cpp` | Physics/kinematic switch, material friction override, startup-default restore |
| `Visual/LabDebugUi.*` | ImGui panel: four pages, English/Chinese, custom plots, overlay switches |
| `Visual/AnimationLabMain.cpp` | Window, render, command line, asset loading, interactive loop, debug draw |

A table in `RunAnimationLab` dispatches probes by `{flag, entry, failureCode}`.
Adding a probe is one row.

## Debug panel

`LabDebugUi.*` is an ImGui overlay on the render frame, not part of the tick. It
reads `LabApp::TickTiming`, `MotionReport`, and `LabKernelState` after
`TickLab()`, and writes only host-side `LabClipTuning`, `LabSettings`, and overlay
switches. With default settings these writes are identity, so simulation is
bit-identical with or without the panel. Probes and headless runs do not
initialize ImGui and pay no sampling or draw cost.

The reference AnimationLab panel has options, animation, performance, and physics
pages. The three showcase layers use the PCMF HUD plus a dedicated
`Pure physics showcase` / `Pure animation showcase` window for animation,
terrain, movement-preset selection, and live layer data. `Esc` only collapses it;
`Ctrl+Q` quits. See [DebugUi.md](DebugUi.md).

## Build options

| Option | Default | Effect |
|---|---|---|
| `CBL_BUILD_DEMO` | `ON` | Build `CBLDemo`; all modes are built together |
| `CBL_BUILD_PHYSICS_LAB` | `ON` | Build `CBL::PhysicsLabCore` |

## Test registration

| Suite | Contents |
|---|---|
| `CBLDemoContactProbe` | `--contact-probe --scene full`: gate, friction A/B, slip |
| `CBLDemoContactProbeCourse` | `--contact-probe --scene course`: gate and slip on the course |
| `CBLDemoFusedDirectionProbe` | `--direction-probe --scene flat`: per-direction slip, knee jitter, playback alignment |
| `CBLDemoFusedCameraTurnProbe` | `--camera-turn-probe --scene flat`: speed hold, support-foot lateral speed, pivot, Lean |
| `CBLDemoPredictionTrackProbe` | `--prediction-track-probe --scene flat`: prediction matches actual displacement over 0.2–1.2 s |
| `CBLDemoLabTuningTests` | Host-only regression for default overrides, reset, per-leg accessors, and connectivity filtering |
| `CBLAnimationLab*` | Animation subset probes; commands use the internal `CBLDemo --mode internal-reference-animation` alias |
| `CBLDemoAnimationField` | `--mode animation --headless --frames 180 --terrain flat`: PCMF field/pose-matching smoke |
| `CBLPcmfInfiniteStairs` | `--mode physics --headless --frames 120 --terrain stairs`: infinite stair stream |
| `CBLPcmfPreviewHeadlessSmoke` | `--mode pcmf --headless --frames 10`: PCMF-only animation smoke |
| `CBLPcmlTests` | Minimal PCML loop: body ownership, plan/lease timing, anchors, debt, determinism |
| `CBLPcmfTests` | PCMF field/pattern/phase/planner/solve/report tests |
| `CBLMotionCouplingTests` | Motion contract, plan slots, prediction/correction, leases, debt |
| `CBLPhysicsLabTests` | Deterministic physics subset regression |
