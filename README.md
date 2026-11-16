# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL test scene" width="100%"/>
</p>

CBL is an engine-agnostic locomotion system for 3D games. It combines a deterministic contact/impulse kernel, a Motion Matching animation runtime, and a typed coupling layer. The kernel owns body displacement; the animation runtime owns pose selection, foot contact, and ground adaptation; the coupling layer defines ownership, timing, and error accounting between the two.

The project targets responsive character movement on slopes, stairs, and uneven terrain while keeping replay, rollback, and host integration deterministic.

The default demo is the **fused** build: the Animation Lab presentation and Motion Matching runtime on top of the CBL kernel. Body displacement is produced only by grounded feet, terrain material selects the friction budget, and a per-toe/heel contact set drives both the grounding gate and the foot-slip gate. The animation and physics labs are subsets of that same build (`--mode animation`, `--mode physics`).

## Design

| Layer | Responsibility | Code |
|---|---|---|
| Kernel | Canonical state, authority, contact budget, friction, impulses, collide-and-slide | `Cbl/` |
| Animation runtime | Motion Matching, inertialization, root motion, foot lock, ground rebase | `Animation/`; Demo adapter in `Demo/Animation` |
| Coupling | `MotionQuery` / `MotionReport` / `MotionLedger`, fixed tick, 1-tick latch | `Cbl/Core/Coupling` (contract + scheduler) |
| Fused demo | Contact-gated displacement, terrain friction, per-foot probes, slip gate | `Demo/App/AnimationLab/Lab/LabKernel.*` |

The kernel provides a 48-byte quantized state, fixed-rate scheduling, contact budgets with friction cones, energy projection, replay hashing, a C ABI, and an LDF data format. The animation runtime is built around a 57-feature (39 base + 18 environment) Motion Matching database, deterministic AABB search, inertialized transitions, two-bone foot locking, and an embed-then-lift ground rebase. The reference host always runs Motion Matching. The coupling layer is specified as a contract, a scheduler, and a ledger.

## Kernel features

- Deterministic contact/impulse kernel with fixed 60 Hz physics and integer tick scheduling.
- Authority grants with priority arbitration and per-channel gating.
- Contact budgets: normal load with slope cosine, friction cones, anisotropic friction, attraction contacts.
- Normal / tangential split (spec §9.4.1): slope drive is applied in the tangent plane, with gravity feed-forward and a pre-clamped static cone; support only constrains the normal, and lift work is booked.
- Collide-and-slide with step handling, teleport events, and support frames.
- Energy budget projection with braking priority.
- Replay frames, state hashing, rollback, golden vectors, and tick-rate matrix tests.
- Stable C ABI for C#, GDScript, Rust, and engine plugins.
- LDF schema for locomotion patterns, turn curves, impulse profiles, and media.

## Animation runtime design

- 57-feature Motion Matching database with AABB search and inertialized transitions.
- Environment features: 2D footprint ellipses, obstacle penalties, height cues.
- Long-horizon query over 20/40/60-frame future intervals.
- Learned Motion Matching compression with projector, stepper, and decompressor networks.
- Two-bone foot lock with world anchors and release rules.
- Embed-then-lift ground rebase for slopes, stairs, and moving platforms.
- Root-motion extraction and 1-tick report to the coupling layer.
- Run: the UAL eight-way Jog loops are manually bound and Shift uses the continuous eight-way blend; Run/Jog start/stop clips play when present, otherwise the loop uses an acceleration ramp. Sprint animations are removed from Animation Lab (source GLBs are kept). Under RM the run gaits fall back to input-driven motion while Walk/Turn keep root motion.
- Fixed 1× run playback: forward/reverse Jog/Run clips always advance at the authored rate, independent of body speed. Slopes add one exception — the **start-up**: tangential acceleration is capped by `μ_s·g·cosθ − g·sinθ` (3.6 m/s² at 32°), so the 1.5–2.6 s needed to reach the authored stride is distance-matched (floor 0.55×, smoothstep back to 1× at `|v_h| = GaitTarget`). Cruise is always 1×, and flat ground never retimes (`SPRINT_PLAYBACK min=1.000 max=1.000`). Accelerating, decelerating, braking, or moving on low-traction ground changes displacement only; it never slows or speeds up the animation. The body keeps the Jog's 2.81 m/s target (left 1.43). Side Jog uses the dominant support foot (left leg for A, right leg for D) as the speed reference: its measured 1× contact speed sets the side target (left ≈2.59, right ≈2.97 m/s), while the animation still plays at authored 1×; the other leg is airborne during the push.
- 1× MM direction transitions: the old host ratio (old primary authored / new target speed) could raise W→S playback to 1.84×. Transitions now run at the authored rate for the full blend. W↔S asks the contact foot for force along the new input immediately; A↔D keeps the validated zero-request stop hold.
- Idle turn-in-place: the controller never writes body yaw while standing; the body only turns through the authored Turn clip's root motion. Up to 45° is head/waist twist (feet planted, ≤1 mm/s sole slide), 45°–133° plays a full Turn90, beyond 133° a full Turn180; the leftover is clamped to a 45° twist instead of being dumped on the spine.

## Coupling design

- Typed downlink query and uplink report with fixed capacity and quantized fields.
- 1-tick latch, authority modes, residual ledger, and fallback paths.
- Height request and pose adjustment split across body and pose spaces.

## Contact-driven displacement

The fused demo runs the kernel as the only writer of body position (spec §1, §9). Movement is **force-driven**: the leg pushes, the ground transmits, and the body accelerates only by what the contact can carry.

1. **Surface data**: each material stores one **surface id**; a shared table holds three numbers per id — static friction μ_s, kinetic friction μ_k, and resistance ratio ρ. This follows the AAA pattern (Source `surfaceprop` + `surfaceproperties.txt`; UE Physical Material + `SurfaceType`).
2. **Force split** (per contact point, share of N_k): `T = min(F_req, μ_s·N)` when the foot sticks, otherwise `T = μ_k·N` and the excess `F_slip = F_req − T` goes into the leg, not the body. `R = ρ·N` is the ground resistance. Only `F_body = max(0, T − R)` accelerates the body.
3. **Stance gate**: only a kernel-confirmed foot whose animation frame marks support may carry force. A swing foot cannot push.
4. **Playback**: Walk keeps distance matching, but **Run/Jog is fixed at 1×**. The input and contact physics set body displacement; they do not retime the animation. A slower relative speed therefore does not produce slow-motion legs.
5. **Braking**: besides the passive friction cone, a touching foot applies a μ_b=0.70 reverse brake impulse; when the leg is not propelling, ground contact eats the old inertia. Run-speed deceleration (Shift release, key release, reversal) temporarily plays the Walk gait (55–70% stance vs Jog's 12–14%) and extends the zero-request hold while the old momentum still opposes the new wish, so run→walk, run→stop and run→reverse all brake on the same contact budget: at 5.53 m/s, 0.73 s / 3.33 m, 0.83 s / 3.06 m and 0.78 s / 2.54 m (peak 1.2–1.5 g, no single-tick velocity jumps). The runtime foot lock is **off**; it only stretched the legs (285 m/s² display acceleration) without fixing the cause.
6. **Per-channel anchor drive** (spec §4 5.4b): the active impulse is split by each probe's net force share and applied at its contact anchor; the kernel reports `TActive = Σ r×J` (0.05–0.92 N·m measured during acceleration). Yaw integration into the facing is not wired yet — the demo's yaw remains input-driven.
7. **Slip health** (spec §13.6): code displacement / stance-foot animation travel, compared every 1 s, must stay within ±5%.
8. **Ground follow**: body height comes from the **support surface**, not from the containment capsule's bottom sphere. Walkable surfaces (normal·up ≥ the slope limit) and low obstacles whose top is within the step height do not block the horizontal sweep; after it, a probe from the containment envelope up one step and down `step + 0.45 m` places the envelope on the measured surface **in the same tick** (no low-pass, no rate limit) and zeroes vertical speed. A drop larger than one step means *left the ground*: vertical speed is kept and gravity takes over, with the landing window sized by one tick of fall. The body is therefore an exact piecewise function of the terrain — slopes continuous, treads discrete — and the **visible** continuity is the animation layer's job: `Animation::UpdateGrounding` absorbs a step's body jump into the display root in the same tick (criterion is geometric: `Δbody_y` minus the rise predicted by the support normal, so slope motion is never absorbed) and releases it at `max(1.6 m/s, horizontal speed × 0.70)`, while the per-foot IK puts each foot back on its own support. Non-walkable probe hits (a tread corner) keep the body grounded; *no* hit at all means the character walked off a ledge and must fall. Smoothing the **body** is wrong: lag on an uphill sinks the capsule into the slope, the containment then reads its own walkable face as steep and the next riser as a wall (5.5 m/s on a 32° slope measured a 0.16 m vertical oscillation). Steep slopes, walls and tall platforms still block; the kernel's blind whole-step retry is disabled while ground follow owns the vertical. Config: `DemoGroundFollowConfig` in `Cbl/Host/Backend`; the gate is `--fused-terrain-probe`. The animation layer treats a **missed** probe as "no information", never as "measured zero": each foot keeps its last real support plane for 0.20 s (`SupportMemorySeconds`) and uses it for the placement, soft-attach, safety-net and foot-pitch channels, so a frame where the ray starts inside the slope no longer collapses the lift target (measured: 0.31 m → 0.06 m used to drop the foot 16 cm in four ticks). The same layer keeps the two-bone IK pole from the previous solve when the runtime knee is nearly straight (perpendicular offset < 35% of the thigh, lift > 0.15 m), which removed the 0.56 m single-tick knee flip at 32° sprint, and caps the lift's acceleration at 200 m/s² so reversals span at least two ticks.

Measured with `--contact-probe` (MSVC dev, 60 Hz): 0 active-impulse ticks without a support foot; net propulsion strictly ordered asphalt 7.06 > wetgrass 4.02 > sand 1.67 > ice 0.98 m/s²; the §13.6 ratio (denominator = stance-foot animation travel) is 1.000 with zero window alarms (per-direction probe: 0.967–1.112); the loaded foot's world slip (mean 0.11 m/s, P95 0.77–0.82) is reported as a diagnostic; stop slide about 11 cm. Forward-run probe `--sprint-probe`: body 2.81 m/s, `SPRINT_PLAYBACK min=1.000 max=1.000` (playback is constant 1× through acceleration and cruise). The `SPRINT_SLIP` line is now diagnostic: at 1× the authored stance sweep is still larger than the 2.81 m/s body speed, so the reported planted-foot slip is ~2.9 m/s; the animation no longer compensates for it by slowing down. The animation side matches AnimLab: 8-way `maxAngleError` 0.047 (`CONTINUOUS_OK`), moving-turn `bodyVelAngle` 0.04, rapid reverse `pairError` 0.000. Tick cost: 30–34 µs flat, 95–105 µs on the course.

Terrain (measured with `--fused-terrain-probe`, 60 Hz, walk 1.07 m/s and sprint 5.5 m/s; visible = body + display root, per tick): flat 5.20 m; 12°/22°/32° slopes travel 5.18/5.23/5.22 m with a per-tick **body** rise of 3.9/7.3/11.7 mm against an ideal 3.8/7.2/11.1 mm — the body tracks the surface exactly at walk **and** at sprint (19.8/34.9/54.0 mm against an ideal 19.5/37.0/57.3 mm), where the old 120 ms body low-pass sank into the slope and oscillated by 0.16 m. Stairs rise one full 0.18 m riser per step in the body and the display root absorbs it: visible step 26.7 mm walking (was 38.8 mm with the low-pass, 180 mm without any smoothing), 65.3/65.9 mm sprinting up/down (the physical lower bound at 2.8 m/s vertical is 47 mm), the stance foot is placed by a single-point probe at the sole centre (window 6 cm up / 25 cm down) and the display root crouches `0.12 × tanθ` on slopes so the trailing leg stays reachable: sole-to-mesh gap 61 mm at 12°, 66 mm at 22°, 77 mm at 32° walk, 28–46 mm when strafing (was 68/117/117 and 50/82/116); planted-foot motion ≤ 89 mm/tick. Sprinting **down** a slope (new `pass=sprintDown`: 110 ticks from the ridge, 8.2/8.6/8.9 m at 12°/22°/32°) keeps the display knee at 0.14–0.19 m/tick (0 frames above the 0.20 m twitch gate) with zero stance-foot penetration; the 32° uphill sprint is 5.68 m and knee 0.1399 m/tick (was 0.5616 with two 0.56 m flips);

Known limits: per-contact `J_k`/torque (spec §5.4b) is not implemented yet — the active impulse is still body-level, so push-leg turning does not emerge; Run/Jog is intentionally fixed at 1×, so the authored stance sweep and the 2.81 m/s body speed do not match at the foot; removing that residual requires asset retargeting, foot placement, or per-foot locking, not playback modulation. Ground follow keeps the *body* on the support surface, so the vertical containment capsule overlaps a walkable slope by up to `r·(1/cosθ − 1)` (5.4 cm at 32°) by design — the capsule exists for walls, the feet own the ground; on the 0.20–0.35 m treads the capsule still touches the next riser, which is why step-up stays in the kernel's `Slide`.

The database now precomputes the contact contract the solver needs (v10): each support run stores its lowest sole point, the foot material-point velocity (ankle linear + ω×r), the ankle line velocity, root-relative feedforward, and wind-up normalized by the actual contact duration. `MotionDatabase::FindContactFrame` / `FindContactEvent` expose them. The fused demo's Run/Jog stride now reads the preprocessed `ContactEvent` average root speed; Walk/strafe, turning, and the per-limb impulse solve still use `MotionFrame::Feet[]` and the velocity servo. A prototype that fed all targets into the impulse solve reduced flat-ground anchor drift to 0.1–2.8 cm mean but regressed side/back and Jog direction probes, so it is not the default path.

## Status

| Area | State |
|---|---|
| Kernel M0 | Complete; test suite and exit gate pass |
| Kernel M1 host backend | Implemented in `Cbl/Host/Backend` |
| Animation sampler | Implemented in `Demo/Animation/AnimationPlayer`; accepts external runtime poses |
| Animation runtime | `Animation/` implemented: 57-feature MM, AABB, inertialization, foot lock, ground rebase, root ledger; the Demo always runs MM |
| Coupling contract | Quantized `MotionQuery` / `MotionReport` / `MotionLedger` / `HeightRequest` and `CouplingScheduler` (latch, reconcile, mode hysteresis) implemented; Demo wiring is Stage C |
| Fused demonstration | Default demo: kernel-owned force-driven displacement, surface table (μ_s/μ_k/ρ), §13.6 slip ratio |

## Platforms

| Platform | Verification |
|---|---|
| Windows x64 | MSVC; demo and kernel tests |
| Linux x64 | CI; GCC kernel tests |
| macOS | CI; clang kernel tests |

## Requirements

| Requirement | Version |
|---|---|
| CMake | 3.24 or newer |
| C++ | C++20; MSVC 19.51+ verified on Windows |
| Ninja | Optional; used by presets |
| GPU | OpenGL 3.3 core |
| Git LFS | Required to clone the `Demo/Assets` GLB files (install once with `git lfs install`) |
| Network | Required for the first configure (SDL3, glm, cgltf, stb, ImGui, GoogleTest, CNL, xxHash, glad) |

## Build

Clone with Git LFS available; if `Demo/Assets/*.glb` came down as pointer text, run `git lfs pull`.

Windows:

~~~cmd
Build\cbl.bat -Task all
~~~

`Build\cbl.bat` 是统一入口：`-Task build|test|gate|format|lint|run`。Windows 侧的入口全部是
批处理，不经过 PowerShell 执行策略，双击或任意 shell 调用都能跑；源码模式扫描的规则实现是
跨平台的 Python（`SourcePatterns` 在 Linux/macOS CI 上也跑它）。细节见 `Build/README.md`。

Manual CMake (presets live in Build/):

~~~bash
cd Build
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
~~~

## Run the demo

Double-click `Build\run-demo.bat` for a menu, or pick a mode directly:

~~~cmd
Build\run-demo.bat                            # default: fused demo (animation + CBL kernel)
Build\run-demo.bat -Mode animation            # animation subset (input-driven movement)
Build\run-demo.bat -Mode physics              # physics subset (window)
Build\run-demo.bat -Mode physics -Headless --frames 600 --hash-every 60
Build\run-demo.bat -Check            # probes + screenshot, no window
~~~

| Mode | What runs | Doc |
|---|---|---|
| default (fused) | Animation Lab + Motion Matching + CBL kernel: grounding gate, material friction, foot-lock slip gate | [Demo.md](Docs/Implementation/Demo.md), [DemoArchitecture.md](Docs/Implementation/DemoArchitecture.md) |
| `animation` | Animation subset: UAL1/UAL2 Motion Matching, foot lock, ground rebase, input-driven movement | [AnimationLab.md](Docs/Testing/AnimationLab.md) |
| `physics` | Physics subset: capsule proxy, contact solve; `--headless` prints `StateHash` | [PhysicsLab.md](Docs/Testing/PhysicsLab.md) |

Scripted use: `Build\cbl.bat -Task run -Mode animation`.

Interactive runs open a Dear ImGui debug panel by default (F1 hides it): overlay toggles,
per-clip / per-leg kernel drive tuning in physical units (N, s, deg, μ, slip limit), performance
charts, and a physics / foot-slip analysis page. The panel scales with the window; only clips
wired into the locomotion graph are listed (Jump/Land/Roll/Swim/Crouch are excluded). `Esc` only collapses the panel; `Ctrl+Q` quits. See
[DebugUi.md](Docs/Implementation/DebugUi.md).

## Integration

| Consumer | Entry point |
|---|---|
| C++ host | `#include <Cbl/Cbl.h>` |
| C ABI host | `#include <Cbl/Abi/CblAbi.h>` |
| Engine host | [Docs/HostIntegration.md](Docs/HostIntegration.md) |

## Documentation

| Topic | Document |
|---|---|
| Architecture overview | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| Kernel | [Docs/Architecture/Kernel.md](Docs/Architecture/Kernel.md) |
| Kernel specification | [CBL架构实现规范.md](CBL架构实现规范.md) |
| Animation runtime | [Docs/Architecture/Animation.md](Docs/Architecture/Animation.md) |
| Animation implementation | [Docs/Implementation/AnimationRuntime.md](Docs/Implementation/AnimationRuntime.md) |
| Coupling | [Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md) |
| Frame pipeline | [Docs/Architecture/FramePipeline.md](Docs/Architecture/FramePipeline.md) |
| Host integration | [Docs/HostIntegration.md](Docs/HostIntegration.md) |
| C ABI | [Docs/CAbi.md](Docs/CAbi.md) |
| Testing | [Docs/Testing.md](Docs/Testing.md) |
| Research and evidence | [Docs/Research/README.md](Docs/Research/README.md) |
| Kernel math audit | [Docs/Research/kernel-math-audit.md](Docs/Research/kernel-math-audit.md) |
| Animation scenarios and bugs | [Docs/Research/animation-industry-bugs.md](Docs/Research/animation-industry-bugs.md) |
| Roadmap | [Docs/Roadmap.md](Docs/Roadmap.md) |

Full documentation index: [Docs/README.md](Docs/README.md).

## Repository layout

| Path | Content |
|---|---|
| `Cbl/` | Engine-agnostic kernel library; installed target |
| `Animation/` | Engine-agnostic animation runtime: database, search, pose, foot lock, ground rebase |
| `Bridge/` | MotionReport → AnimGaitState coupling bridge |
| `Cbl/Core/Contacts` | Snapshots, probes, support, budgets, solving, slide |
| `Cbl/Core/Locomotion` | Authority, input merge, intent, impulse profiles |
| `Cbl/Core/Physics` | State, working state, medium, energy, integrators |
| `Cbl/Core/Coupling` | Contract, scheduler, gait state, latch, pose-offset ledger |
| `Cbl/Math` | Quanta, quantisation, fixed-point arithmetic |
| `Cbl/Abi` | Stable C ABI facade |
| `Demo/` | Reference host: `Kit/` (shared window/render/scene, `CBLDemoKit`), `Animation/` (playback, motion adapter, foot-probe fit) + `Asset/`, `App/{AnimationLab,PhysicsLab}`; the Animation Lab owns the fused demo (`Lab/LabKernel`, `Lab/LabProbesContact`) |
| `Test/` | Kernel, acceptance, host, and framework tests |
| `Benchmarks/` | Kernel micro-benchmarks |
| `Docs/` | Documentation |
| `Build/` | Build system support: CMake modules, build/run/format/lint scripts, generated `out/` |

## Testing

~~~cmd
Build\cbl.bat -Task test            # 64 CTest entries
Build\cbl.bat -Task gate            # clang-cl strict warnings
Build\cbl.bat -Task format -Fix     # clang-format 23.1.2 baseline
~~~

The fused terrain probe also reports the effective playback rate (`pbr`), the display knee's per-tick model-space step (`knee`/`jumps` — the "leg twitch" gate) and the walking lateral drift (`lat`/`drift`, including the `pass=walkUpBack` reverse-face walk). The fused displacement gates are `CBLDemoContactProbe` (flat, gating + slip), `CBLDemoContactProbeCourse` (course terrain), `CBLDemoFusedTerrainProbe` (`--fused-terrain-probe`: slope height follow without a height limit cycle, sprint-down foot/knee continuity, stairs up/down, steep-slope and wall blocking), `CBLDemoFusedDirectionProbe` (`--direction-probe`: per-direction slip, pose jitter, playback alignment), `CBLDemoFusedQuickStopProbe` (`--quick-stop-probe`: reverse-input brake before turning, Walk kept during the stop), `CBLDemoDirectionPredictionProbe` (WASD changes predict straight; view turns predict an arc), `CBLDemoPredictionTrackProbe` (the predicted 0.2–1.2 s path matches the actual displacement), `CBLDemoFusedCameraTurnProbe` (lean-steered camera turns keep run speed; speed, support-foot lateral speed and slip are bounded), `CBLDemoInputBufferProbe` (WA→S key noise, release grace, A→D direction snap), `CBLDemoJitterProbe` (fast A/D alternation must not translate, must stay in Walk, no 0.2x crawl), `CBLDemoFusedStartProbe` (idle→walk picks Walk on tick 0 with planted-foot speed below 1.2 m/s), `CBLDemoFusedOppositeProbe` (keyboard opposites and rapid reversals keep Walk/continuous blend), and `CBLDemoFusedStopProbe` (release keeps Walk→Idle timely without a 0.2x crawl or pose pop). Suite list, acceptance matrix, and measured results: [Docs/Testing.md](Docs/Testing.md).

## License

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
