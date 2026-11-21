# Grounding and slopes

A capsule character does not stay on a slope or a stair by itself. Its spherical bottom turns horizontal
contact into a vertical push, and the contact solver has no notion of the surface to stand on. CBL
splits the problem between the displacement layer, which keeps the body on the support surface, and the
animation layer, which keeps the visible feet and display root on it.

## The grounding problem

Entering a slope horizontally, the contact solver pushes the proxy along the contact normal, which has a
vertical component. Gravity pulls it back on the next tick, and the body height pulses.

* **Slope.** The sphere tangent point sits `r·(1/cosθ − 1)` above the body midline (5.4 cm at 32°,
  `r` = 0.11 m), and the remaining displacement projects onto the normal, so the horizontal component
  loses `sin²θ` per tick. Measured: a 6–7 cm limit cycle at about 8 Hz, 2.3 m in 400 ticks on 32°
  against 7.0 m on flat ground, 0% stance.
* **Stairs.** The sphere touches `√(r² − (r − rise)²)` before the riser edge (0.275 m at rise 0.18 m),
  and the normal steepens as it presses in. Past 45° the step-up test fails, so the body wedges on the
  edge and slides sideways along the riser.

## Industrial primitives

### Rapier snap-to-ground

Rapier teleports the character to the ground at the end of a move when the move starts in contact with
the ground, has a downward component, and ends within the snap parameter of the ground.

### Jolt CharacterVirtual

Defaults of `ExtendedUpdateSettings`:

| Field | Default |
|---|---|
| `mStickToFloorStepDown` | (0, -0.5, 0) |
| `mWalkStairsStepUp` | (0, 0.4, 0) |
| `mWalkStairsMinStepForward` | 0.02 |
| `mWalkStairsStepForwardTest` | 0.15 |
| `mWalkStairsCosAngleForwardContact` | cos(75°) |

### Unity Character Controller

`PreventGroundingWhenMovingTowardsNoGrounding` disables snapping when moving towards an edge,
`HasMaxDownwardSlopeChangeAngle` and `MaxDownwardSlopeChangeAngle` bound the downhill snap angle, and
`GetSlopeAngleTowardsDirection` scales speed up-slope and down-slope.

### Unreal walkable slope

`Walkable Floor Angle` defaults to about 45°. A physics body can raise or lower it with Walkable Slope
Override.

## Embed then lift

The pose-space solve takes one support plane per foot and moves the foot to it.

| Symbol | Meaning |
|---|---|
| `q_i, n_i` | Support plane point and unit normal. |
| `f_i` | Foot reference point. |
| `u` | World up. |
| `d_i` | `n_i · (f_i - q_i)` |
| `c_i` | `n_i · u` |

```text
h_embed = -min_i(d_i / max(c_i, eps)) - epsilon
h_embed = clamp(h_embed, -maxEmbed, 0)
```

```text
l_i = max(0, -(d_i + h_embed * c_i))
l_i = min(l_i, maxLift)
p_i = f_i + h_embed * u + l_i * n_i
```

A two-bone IK places each foot at `p_i`. The solve recomputes `d_i'`: it lifts again when the foot still
penetrates, at most twice, and releases a foot whose float exceeds the limit. On two steps the foot
embeds to the lowest plane, so the low foot lifts less and the high foot lifts more.

## Support classification

The containment layer classifies every hit before it blocks the body:

| Hit | Treatment |
|---|---|
| `n · up ≥ WalkableCos` (default cos 45°) | Ground, not a blocker. |
| Below `sole + step height`, with a walkable top slightly inside | Low obstacle the character can step over. |
| Steep slope above 45°, wall, high ledge | Blocker. |
| No hit | Airborne. |

The low-obstacle test needs a second downward probe. Testing only the hit height also passes a 50°
slope, because a steep slope contacts as close to the sole as a step does (about 0.11 m).

## Step handling

The containment sweep is a capsule, so a step is a sphere contact first and a floor second. CBL keeps
the body snap and the step logic on separate paths:

* A single probe runs from the containment lower envelope upward `ProbeUp` and downward
  `ProbeUp + ProbeDown`. The lower envelope moves to the hit surface in the same tick, with no low-pass
  and no rate limit. The hit point is projected back to the probe center along the hit-plane normal;
  without the projection, the sphere's foot point lands on the uphill side of a slope and the body sits
  about 1 cm too high.
* A drop deeper than one step (`±ProbeUp`) counts as airborne. Vertical velocity is kept and gravity
  takes over; the airborne window covers only one tick of fall, so the landing frame aligns in the same
  tick. A frame that hits a tread edge with a non-walkable normal stays grounded at constant height,
  while a frame with no hit at all must start falling. The two cases cannot share one branch, or the
  character floats past a ledge.
* The kernel's step retry in `Slide` is disabled while ground follow is active
  (`SlideConfig::MaxStepHeight = 0`). It lifts a full step blindly, and the two paths fight each other.

Parameters: `ProbeUp = Support.MaxStepHeight` (same value as the support table entry `StepMaxRaw`, from
`LabMoveConfig::StepHeightMeters` = 0.30 m), `ProbeDown` 0.45 m, landing tolerance 3 cm, probe radius
2 cm.

## Body ground follow

The host backend `Demo/Reference/Host/Backend/DemoHostCharacter` implements the snap in `DemoGroundFollowConfig`.
It is off by default and on in the fused demo; `--no-ground-follow` restores the old path for A/B. The
body is an exact piecewise terrain function: continuous on slopes, discrete on treads.

The display root absorbs only discrete jumps: absorption limit one step (0.18 m), `MaxRootLower`
0.30 m, release rate `max(1.6 m/s, horizontal speed × 0.70)`, release acceleration
`max(20, rate × 20)` m/s². On stairs the root range is `[-0.180, +0.000]`, one full step in and out.
On a slope it does nothing: the body already rises continuously, and visible height equals body height.

The fusion profile enables `RootFollowFeetOnSlopesOnly` and `RootReferenceLowestFoot`, so the root
follows the lowest supporting foot rather than the highest probe point, which would hold the body where
the downhill foot cannot reach and leave 6–8 cm of float on a slope. The frame that absorbs a step jump
skips the lowest-foot reference (`rootJump`), or the two cancel and a sprint descent shows a 0.16 m
visible step. `SlopeCrouchMeters` (0.12 m, target `-0.12 × tanθ`) covers the entry and the swing gap
between feet.

Measured at 60 Hz. "Before" is `--no-ground-follow` walking 400 ticks; "after" is
`--fused-terrain-probe` on the same terrain. "Visible" is `maxVis`, the body plus root change per tick.

| Terrain | Before | After, walk 1.07 m/s | After, sprint 5.5 m/s |
|---|---|---|---|
| Flat | 6.99 m | 5.20 m (300 ticks expect 5.35); visible 0.1 mm | Visible 0.1 mm |
| 12° | 6.68 m = 96% of flat | Body 3.9 mm/tick (ideal 3.8), visible 11.9 mm | Body 19.8 mm (ideal 19.5), visible 19.8 mm |
| 22° | 4.20 m = 60%, height oscillation | 7.3 mm (ideal 7.2), visible 16.2 mm | 34.9 mm (ideal 37.0), visible 34.9 mm |
| 32° | 2.32 m = 33%, 6–7 cm limit cycle | 11.7 mm (ideal 11.1), visible 21.6 mm | 54.0 mm (ideal 57.3), visible 54.0 mm |
| 0.18 m stairs up | Stuck before the riser | 1.08 m; visible 26.7 mm for a 180 mm body step | Visible 65.3 mm |
| Stairs down | One step settles in a single tick | Visible 26.7 mm | Visible 65.9 mm |
| 0.45 m obstacle, sprint | Kernel lifts 0.30 m blindly, then drops back | Blocked at 13.40 m (face minus radius), vertical step 0.1 mm | — |

## Per-foot probes

The animation layer measures the ground under each foot with three support probes (ball, heel, sole
midpoint) plus two lateral probes. Each probe starts 0.24 m above the sole and casts 0.60 m down, so it
cannot hit a higher tread above the foot. `FootDefinition::SoleHalfWidth` (0.05 m) places the lateral
probes level with the midpoint, which gives a gradient across the foot as well as along it.

| Item | Implementation |
|---|---|
| Vertical target | The maximum of the probe set. The body stands on the highest reachable support, so a toe overhanging the next step is still supported by the heel plane. |
| Contact state | Geometric test plus hysteresis (window −0.04…+0.05 m; release needs >0.25 m, >0.08 s, and no model-space rise). Runtime foot phase is not read. A capsule move above 0.5 m in one tick counts as a teleport and resets latches, frozen planes, and lift by one full step. |
| Support plane | Frozen while in contact and anchored at the **world support point a probe hit**, not at the foot reference point. With the foot pitched, the reference midpoint sits 7–8 cm above the sole, so anchoring there freezes the plane in mid-air and the IK raises the whole foot. |
| Display root | Rebase uses the lowest contacting foot (including a resting cross-step foot), clamped to 0.30 m. The continuous-walk window is 6 cm and tightens to 1.5 cm on one ground level. Downward rebase is immediate; upward release is 1.6 m/s. |
| Per-foot IK | The whole foot goes to support surface + 6 mm. Lift and lower share a 3 m/s limit; a clamped target gets one extra lift; a capsule cross-step cancels in the same tick. |
| Slope | The foot rotates to the support orientation **first**, then the layer remeasures and reclassifies contact and rebase; without that order, toe and heel report ±8 cm error on a 32° slope. Seam frames whose normals disagree within one step take their orientation from the toe and heel support points; beyond one step the foot stays rigid on the ridge. |
| Swing step | When a higher step is within 0.22 m ahead, the foot lifts 3 cm early, predicted from its own support plane so a slope does not trigger it. There is no horizontal tread snapping. |
| Support memory | Each foot keeps the last measured support plane for 0.20 s and 0.50 m, and a failed frame reads it for placement, soft attach, the safety net, and orientation. Three measurement tiers gate what counts as a valid frame: `HasSurface` (any point, diagnostics only), `HasContactPoint` (toe or heel midpoint, `RestShift` valid), and `HasRest` (center hit or all contact points). A half-set hit, such as the center line on a ridge seam, uses memory instead of the ±0.24 m step of the three-point maximum. |
| Swing baseline | The swing foot is measured against the terrain under itself, not the body: `lift_baseline = (support under the foot − ground under the body) − display root offset`. It is 0 on flat ground and removes the terrain drop on slopes and ridges. |
| Knee pole and lift | When the leg is nearly straight and the lift is above 0.15 m, the degenerate IK pole uses the hip-to-knee offset solved on the previous tick (`GroundingFootState::KneePoleModel`); otherwise the knee solution flips sides and the calf jumps 0.56 m in one frame. The lift is bounded by hip height minus 5 cm, and `LiftAccelerationMps2` = 200 m/s² clips only reversals above 3.3 m/s per tick. |

## Slope and stair behavior

| Aspect | Slope | Stair |
|---|---|---|
| Body path | Continuous, exact per tick. | Discrete, one step at a time. |
| Display root | No absorption; visible height equals body height. | Absorbs the step jump, then releases it. |
| Foot orientation | Pitched to the support surface, limited to 20 rad/s and 0.80 rad (46°). | Flat on the tread; no pitch at the nosing. |
| Traction | Normal and tangential decomposition. | Step edge treated as a low obstacle, not a contact impulse. |

On slopes the contact model is a per-contact impulse solve: normal load is distributed per contact
point, the tangential target includes the current gravity component `g·dt·sinθ`, and the friction cone
caps the request. The body constraint is `v ← v − min(0, v·n)·n`, shared by up-slope, down-slope, and
flat ground. The tangential servo treats the target speed as speed **along** the slope, adds gravity
feed-forward `a_ff = g·t_z`, caps the request at `0.98·μ_s·ΣN_k` before distribution, transfers the
share of non-driving contacts to the driving foot (capped at 4×), and damps lateral velocity within
0.50 rad (about 29°) of `t` (`MaxLateralDampingRadians`). The target keeps the horizontal part equal to
the wish direction:

```text
t_h = wish_h
t_up = −(wish_h·n_h)/n_up
```

At 32° the margin is small: normal load `m·g·cos32°` = 665 N, kinetic cone `μ_k·ΣN` = 479 N, climb
requirement `m·g·sin32°` = 416 N, surplus 63 N (0.79 m/s²). A horizontal request wastes its normal
component: 479 N horizontal leaves only `479·cos32°` = 406 N in the tangent plane, 10 N short of the
requirement. Load transfer restores the cone to `0.98·599 N / 80 kg` = 7.33 m/s², leaving 2.13 m/s² for
the speed residual after the 5.20 m/s² feed-forward. Walking on 32° therefore keeps a 9% traction margin
(39 N = 0.49 m/s²); 12° and 22° keep 69%; turning and diagonal input still leave 10–23°.

## Known limits

* On a 32° slope, sideways strafe still penetrates 8.3 cm (`FUSED_TERRAIN slope name=slope32
  pass=strafe`). Straddling a steep slope needs foot **roll**, which the collinear sole probes cannot
  express. The fix is the box corners with per-point IK; an extra probe raised a 22° measurement to 0.073.
* `walk_stop` shows about 406 m/s² of display joint acceleration on the start frame while the runtime
  pose on that frame is 20. The residual and planted feet are correct (`clr=-0.004/-0.015`, `gflag=3`),
  so this belongs to start-up timing; `--brake-foot-probe` counts it as `BRAKEFOOT_KNOWN start_spike`.
* The `walkDiag` probe starts from a positive-ramp anchor (yaw = +X) and walks straight uphill, not 45°
  diagonally. The diagonal anchor was never connected to anchor selection, so the defect only reproduces
  in recordings.
* No horizontal support-foot lock, no footstep planning, and no edge pitch. The clips are authored for
  flat ground, so feet can still slide on stairs, land on a nosing, or pass through a riser for a frame
  or two. A 0.43–0.55 m drop from a slope side edge is free fall (correct physics); making it look right
  needs fall and landing clips.
* Uphill potential energy still comes from the kinematic snap, not the drive. Fixing it needs the drive
  target scaled by `1/cosθ` along the tangent plane, with a larger leg power and friction budget — a
  controller and budget calibration, not a grounding patch. Per-contact `J_k` and moments use host-side
  allocation with a linear cone, not a per-point LCP, and load transfer is host policy rather than
  automatic kernel `LoadShare` behavior.
* Sprint uphill is a transient: the uphill sprint gate only requires 0.55·`flat·cosθ`, and the 300-tick
  walk case covers steady state. On a 32° sprint, 35–40 of 110 ticks have no contact point.
  `EarlySlopeContact` (anchoring a swing foot's XZ on first slope contact) applies only with `Sprint`
  active on a slope, because a walkable tread normal would pin the step change on stairs.
* Sprint stairs cover a step in 3–4 ticks (2.8 m/s vertical), so the visible step has a 0.047 m per tick
  physical bound; the measured 0.065 m is already close to it.

## Design decisions

* **The body has no low-pass.** Lag on an uphill slope means the capsule sinks into it: the containment
  layer then classifies its own walkable surface as steep, and the step test measures obstacle height
  against the sunken sole, so the next riser becomes a wall. A 4 cm "snap below, 120 ms low-pass above"
  split was calibrated for walking; sprinting a 32° slope rises 5.7 cm per tick and entered the low-pass
  every tick, sinking 0.25 m before the containment layer pushed back (0.16 m oscillation at 5.5 m/s).
* **Foot placement is measured after alignment.** A four-corner set measured before alignment lifts the
  foot by `halfLength·tanθ` (10 cm at 32°) because the front corners sit higher than the rear ones. The
  corners serve cross-layer decisions only; the three-point set stays the measurement.
* **Pitch comes from the three points, roll from the support normal.** The three sole probes are
  collinear, so a plane fit is noise (4525 frames × 2 feet, `valid=0`), and a joint placement solve
  degenerates to the same answer. A plane fit needs a non-collinear fourth probe, a rig and asset
  change. A 60 ms normal low-pass was also rejected: it raised the 32° walking sole gap from 33 to 36 mm
  and frames above 4 cm from 10% to 14%.
* **Flat ground keeps its 40 ms low-pass.** Direct placement raised the root joint to 400 m/s² against a
  350 limit, and the stop probe to 0.218 m of joint motion per tick, because the three-point maximum is
  only C0 continuous where the contact point switches. The slope crouch likewise uses a fixed 0.12 m
  half-stance: the measured foot spacing pressed the root to −0.21 m on 32°, penetrated the sole by
  13.5 cm, and left `contact=0`.

## Figures

The same 300-tick straight run (`--auto-walk --spawn 4,0`, frame 300):

![Before ground follow](../Assets/ground-follow-stairs-before.png)
![After ground follow](../Assets/ground-follow-stairs-after.png)

Left: the body stops on the first riser edge (0.28 m, below the tread). Right: it walks onto the
fourth tread (0.72 m). On a 32° slope, the sole stays on the surface and the body rises with it:

![Slope follow](../Assets/ground-follow-slope.png)

## Tests

| Case | Assertion |
|---|---|
| Fused slope | Single-tick rise ≤ 2.5× ideal slope rise + 4 mm; **visible height** ≤ 2.5× ideal + 20 mm (2 cm covers the ridge reversal); height within 8 cm of the support surface; horizontal progress ≥ 0.88·`flat·cosθ` when walking, ≤ 1.20·`flat·cosθ` uphill and ≤ 1.30·`flat` downhill; grounded on at least 90% of ticks. |
| Fused stairs | The 0.18 m stair reaches 1.08 m, visible height per tick ≤ 4 cm, the 0.20 m platform steps reach 1.20 m, descent ≤ one step per tick, the wall at 9.70 m still blocks. |
| Fused high obstacle | Sprint into a 0.45 m obstacle stops at face minus radius, no body lift, visible height step ≤ 4 cm (regression for the blind 0.30 m lift). |
| 0°–40° up and down | Foot orientation follows the slope (weight 1.00); frames with residual > 4 cm ≤ 15%, single frame ≤ 0.15 m; root height continuous. |
| Slope idle and stairs | On 32°, both feet flat (pitch ≥ 0.90, residual ≤ 3 cm); on stairs, frames with residual > 4 cm ≤ 15%, rebase frame visible height ≤ 6 cm per tick, leg extension ratio ≥ 0.60. |
| Flat walk and stop | Supporting foot lift ≤ 4 cm while moving; ≤ 2 cm after stopping; `SoleWorld` no more than 2.5 cm above the support surface. |
| Edge, beam, platform, wall | Support plane from the actual contact; foot anchor follows a moving platform; penetration ≤ skin after the root offset. |
| Steep slope, jump, replay | Friction cone produces slip; rebase off in the air; landing penetration ≤ skin; rebase and foot lock are bit-exact. |

Named tests: `FootGrounding.RidgeCrossingKeepsFeetOnTheSurface` (32° ridge crossing: no phase
penetrates, stance residual ≤ 3 cm, foot and visible height ≤ 2.5 cm per tick),
`HostBackend.GroundFollowClimbsSteps` (`W_lift = m·g·ΣΔh`, no full-step lift work on the descent),
`HostBackend.GroundFollowBlocksRampFromBelow`, and
`HostBackend.SupportImpulseSeparatesNormalAndTangentOnUphill` (32° at 1.07 m/s: progress = `v·cosθ`,
tangential loss = `g·sinθ·dt`, no normal gain, lift work = `m·g·Δh`).

## Sources

- Rapier: <https://rapier.rs/docs/user_guides/rust/character_controller_snap_to_ground>
- Jolt: <https://jrouwe.github.io/JoltPhysicsDocs/5.5.0/struct_character_virtual_1_1_extended_update_settings.html>
- Unity: <https://docs.unity3d.com/Packages/com.unity.charactercontroller@1.3/manual/slope-management.html>
- Unreal walkable slope: <https://dev.epicgames.com/documentation/en-us/unreal-engine/walkable-slope-in-unreal-engine>
