# Animation runtime

The animation runtime selects poses, plays transitions, locks feet, and adapts the pose to the ground. It is engine-independent: `Animation/` does not include engine or kernel types. The Demo adapter in `Demo/Animation` converts glTF assets and kernel state.

**Status: borrowed baseline, not approved as the final animation architecture.** The implementation in this directory is a CBL implementation of published Motion Matching, inertialization, foot-lock, and grounding techniques. Motion Matching, foot IK, and ground rebase are not the project's claimed contribution; they exist to make the kernel demo playable and testable. The independent review finds it does not meet the five owner requirements; see [Animation system review](AnimationSystemReview.md). See also [Borrowed components](../Reference/BorrowedComponents.md). The target replacement is the [physics-coupled motion field](MotionAdaptation.md).

## Runtime model

| Component | Responsibility |
|---|---|
| `MotionDatabase` | Clip data, sampled frames, nominally 57 features (about 30 unique; only two feet enter the search), contact events, normalization, AABB index |
| `MotionSearch` | Feature query, cost, environment penalty, AABB and brute-force search |
| `MotionRuntime` | Search cadence, transition, continuous direction blend, pose evaluation, report |
| `RootMotionLedger` | Root delta and distance matching reconciliation |
| `FootLockSolver` | Pending, planted, release, and swing states with two-bone IK |
| `FootAnchorLock` | World anchor for stance pivot and the secondary support foot |
| `FootGrounding` | Display-layer support probes, display root rebase, per-foot placement |

`RuntimeConfig` defaults to 30 Hz search and 60 Hz pose evaluation. The host can lower the search rate without changing the pose rate.

## Database and features

The database builder resamples clips at 60 Hz, classifies support frames, computes features, and builds the search index. The feature vector has 57 dimensions: 39 base and 18 environment.

| Group | Dimensions | Content |
|---|---|---|
| Trajectory position | 12 | Six samples at 0.2, 0.4, 0.6, 0.8, 1.0, and 1.2 s; local `(x, z)` |
| Trajectory direction | 12 | The same six samples; character facing, not displacement direction |
| Left foot | 6 | Position and velocity |
| Right foot | 6 | Position and velocity |
| Hip velocity | 3 | Local |
| Environment | 18 | Six future samples; footprint ellipse center `(x, z)` and body height |

Each feature is normalized as `(x - mean) / std * weight`.

In-place clips keep the root position at zero. The feature builder does not accumulate a synthetic root delta into foot features, so foot positions stay in model space across a loop.

## Search

```text
C(f) = Σ_i w_i * ((q_i - f_i) / s_i)^2 + C_dir + C_env + C_turn + C_horizon
```

`C_dir` is the explicit direction term, `C_turn` is the turn-candidate bias, `C_env` penalizes footprint proximity and vertical overlap, and `C_horizon` is the long-horizon term. The search traverses frames in index order. Equal costs resolve to the lower frame index.

| Search | Use | Structure |
|---|---|---|
| Brute force | Reference and tests | Full scan |
| AABB | Runtime | 16-frame small boxes and 64-frame large boxes, then exact cost |
| Long horizon | Runtime option | Bounded recursive beam rollout over future query intervals |

The AABB path and the brute-force path select the same frame with the same cost.

## Selection and transitions

Candidates are filtered by tags, clip windows, the improvement threshold, cooldown, and turn flags. Host tag overrides in `MotionQuery` can force or exclude candidates for a query.

The runtime supports two transitions:

- Crossfade blends the source and target clips by weight. This is the default.
- Inertialization keeps the target at its authored rate, turns the visible difference into a translation and rotation offset, and decays the offset while integrating the velocity difference. Set `RuntimeConfig::UseInertialization` to enable it. The reference demo uses it.

`PoseHistory` records the final local pose after transition, foot lock, and ground rebase. Search reads the raw query pose, not the corrected final pose. This prevents a foot lock from changing the next search decision.

## Pose pipeline

```text
sample database frame
  -> local TRS
  -> transition offset
  -> root ledger
  -> ground rebase
  -> foot lock
  -> PoseHistory
  -> global transforms
  -> joint matrices and shape snapshot
```

The runtime evaluates one pose per physics tick. It recomputes the root offset from the raw pose, so the offset does not accumulate across frames. Render, contact probes, and the shape snapshot read the same final pose.

## Foot lock

The solver uses an analytic two-bone IK chain for hip, knee, and ankle. The pole vector follows the current knee direction, so the bend plane matches the animation. An unreachable target clamps to the leg length, but the world anchor stays fixed.

```text
Swing -> Pending -> Planted -> Release -> Swing
```

| State | Behavior |
|---|---|
| Pending | The foot approaches the ground; the animation pose drives the foot and the solver prepares an anchor. |
| Planted | The anchor is the contact point projected onto the support plane. The IK target follows the anchor plus platform velocity. |
| Release | The foot releases when the anchor distance, normal angle, root delta, clip change, teleport, or timeout exceeds its limit. The offset fades back to the animation. |
| Swing | The animation pose drives the foot, with penetration protection. |

The fused demo disables runtime foot lock. Contact-driven displacement leaves no horizontal residual for the lock to correct, and IK would stretch the leg against the pose.

## Ground rebase

Inputs:

| Symbol | Meaning |
|---|---|
| `q_i, n_i` | Support plane point and unit normal |
| `f_i` | Foot reference point |
| `u` | World up |
| `h_embed` | Vertical root offset |
| `l_i` | Per-foot lift |

The solver uses feet in the animation support phase with a confirmed support plane:

```text
d_i = n_i · (f_i - q_i)
c_i = n_i · u
h_embed = clamp(-min_i(d_i / max(c_i, eps)) - epsilon, -maxEmbed, 0)
l_i = clamp(max(0, -(d_i + h_embed * c_i)), 0, maxLift)
p_i = f_i + h_embed * u + l_i * n_i
```

It moves each foot to `p_i`, recomputes `d_i`, and iterates up to `MaxIterations`. A foot that still penetrates sets `RebaseClamped`; a foot above `FloatTolerance` sets `FootUnreachable`.

Swing feet do not participate. A downward probe on a swing foot can hit the ground and pull the root to the swing-foot height, which pushes the support foot through the surface.

## Display-layer grounding

`Animation/FootGrounding` works on the final display pose. It does not write the body position, the search query, or `MotionReport`. The host supplies a `GroundProbe` callback.

| Mechanism | Behavior |
|---|---|
| Support probes | Ball, heel, and sole center probe downward from above the sole. A contact latch holds the plane while the foot is planted. |
| Support memory | When a probe misses, the foot reuses its last measured plane for 0.20 s (`SupportMemorySeconds`). A miss is not treated as a zero-height surface. |
| Display root jumps | The root absorbs a discrete step in the same tick. The criterion is `jump = Δbody_y - (-n_xz · Δp_xz / n_y)`, where `n` is the support normal under the body. Slope motion cancels; a stair riser does not. |
| Root release | The absorbed offset releases at `max(RootRiseRateMps, horizontal speed * RootRiseRatePerSpeed)`, with an acceleration limit. |
| Slope crouch | On slopes, the root target is limited to `-0.12 * tan(theta)` (`SlopeCrouchMeters`) so the trailing leg stays reachable. |
| Foot placement | The sole center probes a short window and places the foot on the visible sole, not on a bone midpoint. Soft attach fades the last `0.12 m` (`SoftAttachMeters`) before contact. |
| Body height demand | The remaining gap after per-foot IK drives the display root, up to `0.30 m` (`BodyDemandMeters`). Only a foot ahead of the body and below the capsule plane contributes. |

The runtime has no stair-specific clips. Stairs use the same Walk clips; the display layer places each foot on its own tread.

## Root ledger and distance matching

`RootMotionLedger` reconciles animation displacement with body displacement. It writes a bounded pose offset or a request; it never writes `CanonicalState`.

| `DeltaSource` | Source | Reconciliation |
|---|---|---|
| `RootMotion` | `RootDelta` from extracted root motion | Full 3D delta |
| `DistanceCurve` | `DistanceDelta` along character forward | Horizontal only; vertical comes from ground rebase |

Distance matching computes playback as `bodySpeed / authoredSpeed`, clamped to `[MinScale, MaxScale]`. The reference demo uses in-place Walk and Jog clips, so it reconciles them through `DistanceCurve`. Root-motion clips use `RootMotion`.

## Collision ownership

| Object | Channel |
|---|---|
| Body capsule | Kernel containment layer |
| Skeleton mesh | Animation or host collision channel |
| Head and camera | Host sphere trace with input cancel |
| Feet and legs | Per-foot probes and IK |

## Verification

| Test | Assertion |
|---|---|
| `AnimationSearch.AabbMatchesBruteForce` | AABB and brute force select the same frame and cost. |
| `AnimationTransition.InertializationIsContinuousThenDecays` | The offset is continuous at the switch and decays. |
| `AnimationFootLock.WorldAnchorStaysFixedWhenCharacterMoves` | A planted anchor stays in the world. |
| `AnimationGroundRebase.FlatAndSlopeStayOutOfGround` | Flat and sloped support stay above the surface. |
| `FootGrounding.RidgeCrossingKeepsFeetOnTheSurface` | A ridge crossing keeps both feet on the surface. |
| `AnimationRootMotion.LedgerClampsAndCoupledStoresRequest` | The ledger clamps residuals and stores coupled requests. |

For data formats, host integration, and known limits, see [Animation runtime implementation](../Implementation/AnimationRuntime.md). For probes and command lines, see [Animation Lab](../Testing/AnimationLab.md). For algorithm background, see [Motion Matching](../Research/motion-matching.md) and [Grounding and slopes](../Research/grounding-and-slopes.md). For the target adaptation layer and the claim boundary, see [Motion adaptation](MotionAdaptation.md) and [Positioning](Positioning.md).
