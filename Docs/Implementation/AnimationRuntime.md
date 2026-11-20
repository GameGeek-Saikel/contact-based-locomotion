# Animation runtime

`Animation/` is the engine-independent animation runtime. The demo connects glTF assets, kernel state, support surfaces, and rendering; the runtime does not know SDL, OpenGL, glm, or kernel types.

**Status: borrowed baseline, not approved as the final animation architecture.** The runtime implements published Motion Matching, inertialization, foot-lock, and grounding techniques. It does not meet the five owner requirements (data efficiency, 100-character performance, physics-authoritative coupling, force feedback, terrain response); the independent verdict is in [Animation system review](../Architecture/AnimationSystemReview.md). It is not the project's claimed contribution; see [Borrowed components](../Reference/BorrowedComponents.md). The target replacement is the [physics-coupled motion field](../Architecture/MotionAdaptation.md).

## Code map

| Path | Contents |
|---|---|
| `Animation/Math.h`, `Skeleton.*`, `Pose.*` | Y-up math, joint hierarchy, bind pose, foot chains, pose history, inertialization |
| `Animation/Types.h` | `MotionQuery`/`MotionReport`/`MotionLedger`, 57-dim features, configuration, quality flags |
| `Animation/Database.*` | `ClipData`, `MotionDatabase`, `DatabaseBuilder`, AABB, `.cblmm` |
| `Animation/Search.*` | Feature extraction, cost, environment penalty, AABB/brute force |
| `Animation/FootAnchor.*`, `FootLock.*` | World anchors and two-bone IK; Pending/Planted/Release/Swing |
| `Animation/GroundRebase.*`, `FootGrounding.*` | Embed-then-lift rebase; display probing, contact latch, root rebase, per-foot IK |
| `Animation/RootMotion.*`, `Runtime.*`, `Trajectory.*` | Root ledger, 30 Hz search / 60 Hz pose, forward prediction |
| `Bridge/MotionCoupling.*` | Kernel <-> animation query/report, pose correction, gait projection |
| `Demo/Animation/MotionAdapter.*` | glTF sampling and final pose write-back |

## Spaces

Animation uses Y-up, +Z forward, +X right (glTF and the demo). The kernel uses Z-up. Conversion happens only in the demo adapter; positions map (X,Y,Z) -> (X,Z,Y). Foot-lock IK solves in model space, anchors are stored in world space, and report anchors are converted back by the bridge. Root offsets write the pose only, never `CanonicalState`.

## Motion database

`DatabaseBuilder` performs these steps:

1. Resample at 60 Hz.
2. Detect real root motion from root-joint translation; otherwise generate a synthetic distance track from support-phase speed.
3. Annotate foot contact with a lowest-point band, vertical-speed threshold, and two-frame hysteresis. Authored speed for in-place clips is **2 × mean horizontal foot peak-to-peak displacement / period**; ball roll inflates per-sample support speed, so it is not used.
4. Compute 57 nominal features: trajectory position (12), trajectory direction (12), two feet (12), hip speed (3), environment footprint (18). Only feet 0 and 1 enter the search; the 18 environment dimensions repeat trajectory position and body height, while the environment cost reads the query proxies directly. The effective control is closer to 30 unique values. In-place clips keep `RootPosition` at zero so foot features do not drift.
5. Compute mean and standard deviation with a per-group standard-deviation floor, build 16/64-frame AABBs. Coverage is per clip only; missing-direction/query coverage warnings are not implemented (the current warnings are empty-clip only).
6. Preprocess contact impulses (v10).

### Contact preprocessing (v10)

Each contiguous `FootPhase::Support` run is a `ContactEvent`; each frame has a `ContactFrame`. Both are built ahead of time; the runtime never reconstructs them from the pose.

| Quantity | Definition |
|---|---|
| Contact point | Lower of ball and heel in model space; switches as the foot rolls |
| `ContactFrame::FootVelocityLocal` | Material-point velocity = ankle linear velocity + ω×r, including foot rotation |
| `ContactFrame::BodyVelocityLocal` | Ankle/leg-root linear velocity; not `-FootVelocityLocal` |
| `ImpulsePerKilogramLocal` | Ankle velocity minus animated root velocity; compensates leg-root translation |
| `ContactFrame::WindupScale` | Contact frame index / total frames, normalized by actual animated contact time |
| `ContactFrame::ContactSeconds` | Whole-contact duration, repeated per frame for O(1) lookup |
| `ContactEvent::BodyVelocityLocal` | Mean animated root velocity over the contact |
| `ContactEvent::ImpulsePerKilogram` | Feed-forward impulse magnitude for diagnostics and calibration |
| `ClipInfo::ContactSpeedMps`, `ContactSeconds`, `ContactImpulsePerKilogram` | Median support speed, mean contact duration, median impulse |

For Jog, the toe/heel material point is about 6.9 m/s, the ankle about 3.5 m/s, and the root 2.81 m/s. Using the point velocity as body speed pushes the body too fast. The builder clamps first/last-frame roll spikes: a frame above twice the contact median is scaled to that cap (floor 0.35 m/s). For loops, the mean impulse is subtracted so the net loop impulse is zero. Samples are sorted by (clip, foot, frame) and found with `FindContactFrame` / `FindContactEvent`.

`.cblmm` is little-endian: magic, version, frame rate, skeleton, clips, frames, normalization, weights, coverage. The current version is 10. `MotionDatabase::Load` accepts version 10 only; older, corrupt, or non-finite files return false. Loading rebuilds the derived search index. Run/Jog non-strafe support speed reads the `ContactEvent` mean; Walk, strafe, turning, and per-limb impulse solving still read `MotionFrame::Feet[]`.

## Search

- Brute force and AABB return the same frame and cost; frames are visited in ascending order and ties take the lowest index.
- The current frame is always a candidate. Same-clip candidates within `IgnoreSurroundingFrames` are suppressed, not filtered.
- Default threshold is 0.90. The Lab uses 0.82, 12 ignore frames, 21-tick cooldown, 10 Hz, `DirectionWeight = 10`, and `FrameContinuityWeight = 0.05`.
- `DirectionWeight` compares candidate root direction with the query's final 1.2 s direction. Without it, pure strafe degenerates to a diagonal clip.
- Run binds `Run_*` or UAL `Jog_*` explicitly. Run is preferred; otherwise the eight Jog loops are bound. Loop segments do not lock a clip; one-shots use `RunEnter`/`RunExit` and `MotionQueryFlagLockSelection`. `MotionQueryFlagRun` marks the run layer.
- Search reads `QueryPose`/`QueryHistory`, never the final pose after foot lock or rebase; reading it creates a lock -> frame change -> lock feedback loop.
- Environment cost is 2D ellipse distance plus vertical overlap to `EnvironmentProxy`. Flat Lab scenes use zero proxies; `--scene full` fills them from static boxes.
- `MaySearchThisTick` returns false only when no search is possible, so the host can skip expensive query data. True is conservative; turn and selection locks are decided in `Tick`.
- Long-horizon search is a bounded recursive beam rollout with top-K candidates, discounted future cost, and 1.4/1.6/1.8 s root-delta terms. `LongHorizonDepth`/`Beam` control the budget.

### Search hot path

| Item | Implementation | Reason |
|---|---|---|
| Normalization | Build `FeatureScales` once per `Search` | Avoid 57 per-frame standard-deviation floor checks |
| Current-frame cost | Compute once | Avoid duplicate finite checks and assignment |
| Filter context | Hoist current clip and frame count | Avoid two `GetFrame` lookups per candidate |
| Box lower bound | Index range from `FirstFrame / 16` | Avoid scanning small boxes per 64-frame box |
| Pruning margin | Subtract `max(0, TurnMatchBonus)` | Turn candidates have a negative bias; otherwise whole clips are pruned |
| Long-horizon window | Per-clip root-displacement prefix sum, O(1) | Avoid 84/96/108 Vec3 additions per frame |
| Rollout | Reuse AABB traversal and pruning; memoize by (horizon, current clip) | Avoid beam × depth full-database scans |

Memoization is exact: lookahead depends only on the horizon and current clip, because filtering uses the clip and its frame count, not the current frame. Pruning is exact: a pruned box's lower bound is strictly worse than the current best, and tie-breaking is unchanged.

Per-tick fixed cost: `Initialize` validates `MotionDatabase::IsValid()` once and `Tick` reads the cached `DatabaseValid` flag, instead of walking all frames and 57 features every tick. The continuous layer calls `SampleFrame(..., false)` for four direction poses to skip four full-skeleton `ComputeGlobals` calls; the blended result is evaluated once.

## Pose pipeline

Each physics step:

1. Sample the frame with linear interpolation and shortest-arc slerp.
2. Save the raw target pose as `QueryPose`/`QueryHistory`.
3. Transition:
   - **crossfade** (runtime default): source and target keep playing and blend by smoothstep weight.
   - **inertialization** (Lab default): target plays at full speed, the switch-pose difference decays as an offset, and the old pose is the previous tick's final pose. Normal moves 350 ms; Turn 200 ms; Idle-to-Walk 180 ms; snap turns 350 ms.
4. Store the final local pose in `PoseHistory` (8 frames).
5. Reconcile the root ledger. Blended low-passes to a single-frame residual; Coupled writes a request.
6. Ground rebase for support feet only, if enabled.
7. Foot lock, if enabled: world anchor, platform speed, release conditions, two-bone IK, horizontal only.
8. Evaluate globals once. The demo writes the local pose to `AnimationPlayer`; rendering, probes, and shapes share it.

The runtime supports `GroundRebaseSolver`, but the demo sets `EnableGroundRebase = false` and uses `Animation/FootGrounding` after the final pose. The paths are not stacked. The demo also disables the runtime root ledger in favor of the coupling ledger.

## Root motion

`EnableRootMotionExtraction` defaults off. When enabled, `SampleFrame` strips horizontal X/Z root translation for `RootPolicy::Extract` clips; `MotionReport::RootDelta` keeps the world displacement. Vertical displacement stays with grounding; non-Turn root yaw is not consumed.

The Lab's `--rm` enables extraction and `RootMotionDriven` movement: position comes from `Report.RootDelta` followed by horizontal collision and ground snap. `MotionReport` exposes `DistanceDelta` (distance-curve advance) and `RootMotionExtracted`. In-place clips reconcile by distance curve (horizontal only); extracted clips reconcile by root delta; the bridge writes `DeltaSource`.

Root-bone yaw uses the bind-pose root forward (`RootBoneYawOffset`). UAL bind roots face -Z; comparing against model +Z would return a constant π and make a 50° test always true.

Run is the exception: UAL RM root speed does not match the in-place stride. Under `--rm`, the Lab rewrites Run/Jog loop frame speed to 2.8 m/s (one-shots to 0) and drives Run from input; Walk and Turn still consume root motion.

## Continuous direction and turning

`LocomotionBlend` and `RunLocomotionBlend` blend eight loops at a shared normalized phase. The phase is normalized after database construction by rotating each in-place loop so the first support start is phase 0; otherwise UAL Jog backward clips are about 0.32 cycle out of phase. The runtime blends the two adjacent directions with a periodic Catmull-Rom across four clips. Tangents are `(next - previous) / 2`, so position and velocity are C1 at 45° anchors and there is no 360° seam.

| Field | Runtime default | Lab |
|---|---|---|
| `MaxDirectionRateRadPerSec` | 3.0 | 6.5 fused / 4.5 animation |
| `DirectionRateGain` | 2.5 | 0.5 fused / 0 animation |
| `MaxDirectionRateLimitRadPerSec` | 6.5 | 10.0 |
| `SnapAngleRadians` | 3.2 (off) | 1.92 (110°) |

`MotionQuery.DirectionRateOverrideRadPerSec` overrides the rate; the Lab sets it to `TurnDirectionTractionMps2 / v` for running. A change at or above `SnapAngleRadians` switches directly and starts one short inertialization; 45° neighbors still use Catmull-Rom.

Turn-in-place adds a Lean layer. `LeanClipIndices` holds `Jog_Fwd_LeanL/R` at the run phase. The host requests `TurnInPlaceWeight` and `TurnInPlaceDirection`; the runtime smooths the weight over 0.08 s and drives it to zero before switching sides. The layer is Run-only. Host weight is the larger of body yaw rate and turn demand (camera rate or view error × speed ÷ leg traction).

The support-foot pivot uses `FootAnchorLock`: weight 0.90, 0.04 s fade-in, 0.10 s fade-out, 0.22 m break distance, anchored on the landing tick. It applies to forward travel only; strafing does not anchor.

Standing turns are authored root-motion clips. The controller does not write body yaw while stationary. Up to 45° uses spine/neck/head twist with a 45° limit; the Turn90/Turn180 split is at 133° by the clip end angle closest to the request. The whole clip plays, residual angle goes to the upper body, and a new request or cancellation calls `CancelTransition()` and forces a search.

## Foot lock

State: `Swing -> Pending -> Planted -> Release -> Swing`. Release conditions: support lost, anchor distance, normal-angle change, root delta over threshold, teleport/rollback, clip switch, timeout, or unreachable IK. A clip switch enters `Release` and fades to the new clip's foot position.

IK is two-bone analytic (hip-knee-ankle) with the current knee direction as pole, preserving the authored bend plane. A fixed world +Z pole flips the knee on side and backward poses. When reach is exceeded, the target is clamped but the world anchor stays fixed. Foot lock solves horizontal position; vertical ankle height remains animated.

Foot lock is off by default in the demo; under contact drive it turns residual into leg stretch. Turn clips and continuous direction blending disable it: RM Turn already contains an authored pivot, and position IK made the support foot release and replant repeatedly. Crossfade uses an effective frame blended from source and target phases; if either side is a Turn clip, the transition skips foot lock.

## Ground rebase

For each support foot:

```text
d_i = n_i · (f_i - q_i)
c_i = n_i · up
h_embed = clamp(-min_i(d_i / max(c_i, eps)) - eps, -maxEmbed, 0)
l_i = clamp(max(0, -(d_i + h_embed * c_i)), 0, maxLift)
p_i = f_i + h_embed * up + l_i * n_i
```

Only `FootPhase::Support` feet participate; a swing foot can hit the ground on a downward sweep and would pull the root to swing-foot height. The solver iterates up to `MaxIterations` (default 2) to remove remaining penetration. Airborne frames disable rebase; the landing frame starts with `h_embed = 0`.

## Display grounding

`Animation/FootGrounding.*` runs on the final display pose, after `GetFinalPose()` and before writing `AnimationPlayer`. It writes only display-root translation, ankle rotation, and leg local rotation. It does not move `Movement.Position`, write queries/search/`MotionReport`, or change runtime foot-lock state.

1. Each foot probes ball, heel, and sole mid. The probe starts `ProbeUp = 0.24 m` above the sole and extends `ProbeDown = 0.60 m` down. Points are rigid-body positions rotated by the runtime ankle; adding one sole offset to ball and ankle would produce one point too high and one too low.
2. Rest displacement is the largest of the three. The foot is rigid; resting on the highest reachable support prevents another point from entering a higher face.
3. Contact uses geometry, not runtime phase. Enter within `ContactWindow`; leave when the foot exceeds `ContactLoseWindow = 0.25 m`, after `ContactHoldSeconds = 0.08 s`, or on a model-space rise above `ContactRiseLimitMps = 0.30 m/s`. A geometric release at `ContactReleaseMeters = 0.04 m` prevents a foot from hanging in the air. The support plane is frozen during contact so a sliding foot cannot make the root sink one stair per step. The plane anchors on the probe hit that determined rest displacement, not the foot reference point.
4. The display root absorbs discrete jumps only. The geometric test is `jump = Δbody_y − (−n_xz·Δp_xz / n_y)`, where `n` is the normal under the body. On a slope the second term equals body rise, so `jump ≈ 0`; on a tread it is a full step. The root absorbs the jump in the same frame, clamped to one stair, then releases at `max(RootRiseRateMps, horizontal speed × RootRiseRatePerSpeed)` with a `RootAccelerationMps2` cap.
5. On slopes only, the root follows the lowest contact foot to put the trailing leg back inside reach. Flat ground and treads do not follow feet; the body is already on the surface.
6. Each foot is sent to the support surface plus `Skin = 0.006 m`, with `MaxLiftRateMps = 3.0 m/s` and an acceleration cap. Near leg-length limits, lift is scaled to the remaining reach. The visible sole is the single geometric truth; `FootSolePoint` is only the two-bone IK driver.
7. On slopes, the foot rotates toward the support plane before contact is measured; otherwise a 32° slope reports a false ±8 cm toe/heel error. Curvature pitch/roll uses the residual against the current support plane; flat ground has zero residual.
8. Placement is measured before the display root is written. Every foot target subtracts the root offset, so a root that absorbed a stair does not make the short placement probe miss its floor.
9. Swing-foot baseline: `lift = support surface below the foot − ground below the body − root offset` (downward only). The last few centimeters blend through `SoftAttach` with weight 1 at contact. This removes extra float from body-relative poses: 74 -> 29 mm on a 22° ridge, 36 -> 11 mm on 12°.
10. Foot-demand body follow: if a foot is still above its support after per-foot IK, the root moves down toward the residual, limited by `RootFootDemandRateMps = 1.20 m/s`; `BodyDemandMeters = 0.30` covers one stair. Only a forward foot whose support is below the capsule sole plane creates demand. This descends the body before a lower tread is reached.
11. A teleport above `TeleportDistanceMeters = 0.50 m` resets the contact latch, frozen plane, lift, and model-space speed; a stale plane would hold the foot above the ground for many frames.

Grounding is enabled by default; `--no-foot-grounding` disables it. It has no horizontal support lock, no stair-foot placement planner, and no foot pitch on stair edges. Stairs still use flat Walk clips.

## Demo integration

- Motion Matching is always enabled. WASD moves relative to the control frame; facing follows the control frame and turn-rate tiers.
- The demo loads UAL1, merges UAL2 clips by node name, and loads the authored Jog entry supplement in `Demo/Assets/JogEntrySupplement`. Sprint clips are not loaded. Search excludes Jump, Land, Roll, Swim, Crouch, and Lean loops.
- UAL1/UAL2 supply native eight-way Walk, Jog, and Crouch. Turn90 comes from UAL1 and Turn180 from UAL2; RM variants provide `RootYawDelta`. Missing direction loops are synthesized by `MotionAdapter`; they are runtime placeholders.
- Each Walk/Jog clip's target speed comes from its own foot travel. The host interpolates an eight-direction speed table; strafe and diagonal entries use forward as the cap.
- Walk playback is distance-matched; `PlaybackAlign` (0.80–1.35, support-foot speed, 3/s low-pass) absorbs authored-speed error. Run/Jog uses `PlaybackRateOverride = 1.0`, so acceleration and slip do not change cadence. Slope cruising stays 1× and only run start is retimed. A reverse brake hold hands playback to distance matching.
- Query support comes from `HostCharacter.SubBodySupport`, mapped by probe index and bone node to feet, then converted to model space. Environment proxies come from static `SceneCollision` boxes within 6 m (up to eight).
- The foot-bone-to-sole offset is calibrated from the lowest toe/heel point in Idle (about 6 cm for UAL). Without it, ground rebase pulls the root down about 7 cm and foot lock becomes unreachable.
- Prediction covers 0.2–1.2 s. Direct WASD changes are straight; view turns produce a bounded arc that becomes straight after alignment.
- Facing follows horizontal velocity at up to 8 rad/s; while moving it follows the control frame. Turn-in-place flags are set only with no WASD input, speed below 0.2 m/s, and facing error above 60°; movement input cancels the turn.
- The final local pose is written through `AnimationPlayer::ApplyLocalTransforms`. The HUD shows MM state, clip, cost, support/environment counts, transition weight, and root offset; `--trace-mm` adds cost, evaluated frames, foot-lock phase/release, quality flags, and blend angle.
- The default draw shows the cyan query trajectory and amber candidate trajectory; `--no-trajectory` disables both.

## Replay

`MotionRuntime::SaveState`/`LoadState` serializes the tick transient: current and previous frame, frame alpha, search accumulator and cooldown, ground flag, crossfade source/elapsed, transition flags, last search result, continuous-blend angle and validity, `ForceSwitch`, final and query poses, both pose histories, transition state, foot locks, and root ledger. The state version is 6.

The blend angle must be in the snapshot: it persists across ticks and determines the eight clip weights. Reseeding it after load makes the first ticks of continuous walking diverge from the recording.

## Limitations

- The representation is humanoid: the search uses two feet, the 8-way blend is fixed at 8 directions, the adapter hard-codes left/right chains, and the solo anchor solver has one active foot. The kernel/contract capacity is eight channels; the animation representation is not.
- The nominal 57-D vector has about 30 unique values; there is no angular/lateral velocity, torso/aim, contact-phase, support-normal, load/force, style, or morphology channel. Force/impulse data is not in the animation contract.
- UAL clips are in-place and contain no authored stair, slope, or stop locomotion. Display grounding and Motion Matching transitions cover those cases. Synthesized directional loops are placeholders, not motion-capture quality.
- Environment proxies cover static boxes only. Triangles, moving platforms, and complex meshes need host extensions.
- Long-horizon search is a bounded recursive beam rollout, not an exhaustive expansion.
- LMM and a full Stage C authority/height write-back path are out of scope.
- Runtime foot lock and the secondary foot anchor are off by default; under contact drive they stretch the leg instead of removing the residual.
- Display grounding has no horizontal support lock, no stair-foot placement, and no foot pitch on stair edges. Stairs still use flat Walk clips; vertical body height is a host ground-follow snap, not a contact impulse.
- The current animation-owned cost is about 24 us/character flat and 69-82 us/character course; 100 characters are 2.4-8.2 ms, 1.6x/4.0-5.4x over the 1.5 ms target. There is no 100-character benchmark or shared database.
