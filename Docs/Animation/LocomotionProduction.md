# Locomotion production

This page describes how to author a locomotion clip by hand when the installed libraries do not cover the case, how to measure its stride, and how that measurement becomes the binding values that the phase and the drive checks read. For clip names and directional coverage, see the [UAL asset map](UALAssetMap.md).

**Borrowed reference.** The workflow and the measurements describe the borrowed UAL assets and the reference lab. They set an authoring requirement; they are not a claim about the target animation layer.

## Asset boundary

- The installed `UAL1.glb` and `UAL2.glb` are CC0. You may use, modify, and ship them.
- Do not extract data from paid packs or the old viewer PCK. Use public viewer screenshots only as observation references.
- Author the shipped asset on the CBL/UAL1 skeleton, and do not label the result with a paid asset name, `Source`, or `Quaternius`.

## Skeleton measurements in `UAL1.glb`

The armature object is `Armature`, root at the origin, Z up. The character faces -Y, its left is +X, and its right is -X.

| Landmark | Left | Right |
|---|---|---|
| Rest ball | (0.089, -0.113, 0.015) | (-0.089, -0.113, 0.015) |
| Rest ankle (calf tail) | (0.089, 0.036, 0.104) | (-0.089, 0.036, 0.104) |
| Rest wrist | (0.739, 0.065, 1.441) | (-0.739, 0.065, 1.441) |
| Rest shoulder | (0.192, 0.065, 1.441) | (-0.192, 0.065, 1.441) |
| Hip head | (0.089, -0.001, 0.932) | (-0.089, -0.001, 0.932) |

## IK setup

- **Legs.** Add an IK constraint to `foot_l` and `foot_r`, target an empty at the ball with `chain_count=3`, and pole at knee plus `(0, -0.6, 0)` with `pole_angle = -90` degrees on both sides. The ball then sits exactly on target and the knee bends forward. Keep the ball at `z = 0.015` for planted contact and raise it to 0.20-0.30 for swing.
- **Arms.** Add an IK constraint to `lowerarm_l` and `lowerarm_r`, target the wrist with `chain_count=2`, and pole at `(sign * 0.10, 0.10, 1.02)` with `pole_angle = -90`. Wrist targets sit in front of the chest: x about +-0.16, y about -0.18 to -0.36, z about 1.22 to 1.30. Do not copy world-space rotation to the hand; it points the hands sideways.
- **Hands and body.** Curl the fingers with local X = -65 degrees and the thumbs with X = -35 degrees. The chains are `index`, `middle`, `ring`, `pinky`, and `thumb`, each `_01/02/03` with an `_l` or `_r` suffix. The `root` bone location drives weight shift and bob. On `spine_03` and `pelvis`, local X leans forward, Z leans sideways, and Y twists; on the head, X nods, Z tilts, and Y turns.

## Stride calibration

Measure the free clips in Blender at 60 Hz, in place, from ball positions:

| Clip | Frames | Ball travel | Stance travel |
|---|---:|---:|---:|
| `Walk_Loop` | 32 | 0.81 m | about 0.5 m |
| `Jog_Fwd_Loop` | 22 | 1.45 m | about 0.74 m |
| `Sprint_Loop` | 16 | 1.32 m | - |

One cycle is `frames / 60` s, so the authored rate is `60 / frames` cycles per second and the clip's own speed is `travel * 60 / frames`: a 32-frame walk with 0.81 m of travel is 1.52 m/s, and a 22-frame jog with 1.45 m is 3.95 m/s. A 32-frame jog with 0.4 m of foot travel would need 0.75 m/s and slides at runtime; that is a blockout, not a speed-correct loop. For lateral and backward directions, scale the travel axis and document any stride that cannot be reached.

The measurement is baked into the per-animation binding view; the [Project config](../Reference/ProjectConfig.md)
authors only the identity and the contact parts:

| Baked measure | Source of the value |
|---|---|
| Stride | Ball travel per cycle from the in-place clip; cross-check against the root displacement of the `_RM` clip |
| Cadence limit | The highest playback rate at which the support-foot drift gate still passes; a property of the asset |
| Stance window | Stance frames divided by 60 at the authored rate, from the contact phase of the clip |
| Sole-point count | The sole points the contact frame carries per limb (1-4), from the rig's sole geometry |
| Pattern regime | The gait regime the animation presents |
| Part and contact indices | The contact parts and their per-part stance indices, measured from the clip |

The studio then reports whether the pair is usable: `onset < stance_window_s`; the per-row `friction` covers the signed per-tick drive envelope on the CBL plant load with its 2% margin, and the kernel transition brake is not part of the row value; and the clip's own speed does not exceed `stride_m * cadence_max_hz`. The complete table is in [Drive numbers](../Architecture/DriveNumbers.md) section 8; a declared `friction` below the row requirement is a warning, and a clip whose own speed exceeds the cap is reported rather than clamped. The baked view cannot add drive, so a clip outside the cap is re-authored or the mismatch is reported. The phase rate and the clamp are in [Phase model](../Architecture/PhaseModel.md).

## Direction convention

Name a direction by the direction of travel. The character keeps facing -Y.

| Name | Travel direction | Name | Travel direction |
|---|---|---|---|
| `Fwd` | -Y | `Bwd` | +Y |
| `Fwd_L` | (-Y +X) normalized | `Bwd_L` | (+Y +X) normalized |
| `Fwd_R` | (-Y -X) normalized | `Bwd_R` | (+Y -X) normalized |
| `Left` | +X | `Right` | -X |

For diagonal and backward loops the feet still point mostly forward. Change the step vector, not the facing.

## Deliverables per group

For Walk and Jog, deliver eight loop actions per group (`Walk_Fwd` through `Walk_Bwd_R`, `Jog_Fwd` through `Jog_Bwd_R`), one GLB per group containing all eight skeleton-only animations, one contact sheet per direction (front view acceptable, three-quarter preferred), a `report.md` with frame counts, contact phases, known defects, and the exact render and export command, and a loop-seam check where the first and last frame poses differ by zero or negligibly.

Use a 60 Hz scene, 32-frame walk loops and 22-frame jog loops, key poses at 4-6 frame intervals, and 8-12 keys per loop. Every planted foot needs a contact phase: ball `z == 0.015` and x/y drift consistent with the intended in-place speed. The swing foot clears the ground (ball `z >= 0.18`) and bends the knee.

## Acceptance

A clip is not accepted if the feet slide visibly during contact, the swing leg stays straight, the body has no weight shift, the hands are open claws or point sideways, the loop seam pops, or the clip is a renamed or extracted paid asset.
