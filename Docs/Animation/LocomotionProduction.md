# Locomotion production

This page describes how to author a locomotion clip by hand when the installed
UAL libraries do not cover the case. Native eight-way Walk comes from UAL2.
Native eight-way Jog and Crouch come from UAL1. For clip names and directional
coverage, see the [UAL asset map](UALAssetMap.md).

## Asset boundary

- The installed `UAL1.glb` and `UAL2.glb` are CC0. You may use, modify, and ship them.
- Do not extract data from paid packs or the old viewer PCK.
- Use public viewer screenshots only as observation references.
- Author the shipped asset on the CBL/UAL1 skeleton.
- Do not label the result with a paid asset name, `Source`, or `Quaternius`.

## Skeleton facts in `UAL1.glb`

- Armature object: `Armature`, root at the origin, Z up.
- The character faces -Y. Character left is +X. Character right is -X.
- Rest ball positions: L `(0.089, -0.113, 0.015)`, R `(-0.089, -0.113, 0.015)`.
- Rest ankle (calf tail): L `(0.089, 0.036, 0.104)`, R `(-0.089, 0.036, 0.104)`.
- Rest wrist (lowerarm tail, hand head): L `(0.739, 0.065, 1.441)`, R `(-0.739, 0.065, 1.441)`.
- Rest shoulder (upperarm head): L `(0.192, 0.065, 1.441)`, R `(-0.192, 0.065, 1.441)`.
- Hip head: L `(0.089, -0.001, 0.932)`, R `(-0.089, -0.001, 0.932)`.

## IK setup

### Legs

- Add an IK constraint to `foot_l` and `foot_r`.
- Target: an empty at the ball (foot tail), with `chain_count=3` (thigh, calf, foot).
- Pole target: knee + `(0, -0.6, 0)`, with `pole_angle = -90` degrees on both sides.
- This puts the ball exactly on target and bends the knee forward.
- Keep the ball target at `z = 0.015` for planted contact. Raise it to 0.20–0.30 for swing.

### Arms

- Add an IK constraint to `lowerarm_l` and `lowerarm_r`.
- Target: an empty at the wrist, with `chain_count=2` (upperarm, lowerarm).
- Pole target: `(sign * 0.10, 0.10, 1.02)`, with `pole_angle = -90` degrees on both sides.
- Wrist targets in front of the chest: x about ±0.16, y about -0.18 to -0.36, z about 1.22 to 1.30.
- This produces elbows down and hands in front.
- Do not use world-space copy rotation on the hand. It points the hands sideways.

### Hands

- Curl all finger bones with local X = -65 degrees to make a fist.
- Thumb bones can use X = -35 degrees.
- The finger chains are `index_01/02/03`, `middle_01/02/03`, `ring_01/02/03`,
  `pinky_01/02/03`, and `thumb_01/02/03`, each with an `_l` or `_r` suffix.

### Body

- The `root` bone location drives weight shift and bob. World axes are close to
  the root local axes.
- On `spine_03`, local X leans forward (positive leans forward, -Y). Local Z
  leans sideways (positive leans character-right/-X; use negative to lean
  left/+X). Local Y twists.
- `pelvis` uses the same convention.
- On the head, local X nods, Z tilts, and Y turns.

## Stride and cadence

The values below come from measuring the free UAL1 clips in Blender (in-place,
ball positions):

| Clip | Frames | Ball travel | Stance travel |
|---|---:|---:|---:|
| `Walk_Loop` | 32 | 0.81 m | about 0.5 m |
| `Jog_Fwd_Loop` | 22 | 1.45 m | about 0.74 m |
| `Sprint_Loop` | 16 | 1.32 m | - |

Use Walk at 32 frames and Jog at 22 frames. A 32-frame jog with 0.4 m of foot
travel slides at runtime. It is a blockout, not a speed-correct loop. For
lateral and backward directions, scale the travel axis. Document any
unreachable stride.

## Authoring method

- Use a 60 Hz scene.
- Walk loops use 32 frames. Jog loops use 22 frames. Frame 0 and frame N must match.
- Key poses at 4–6 frame intervals. Use Bezier interpolation for the body, but
  avoid overshoot on planted feet.
- Use 8–12 keys per loop, not 5.
- Every planted foot needs a contact phase: ball `z == 0.015` and x/y drift
  consistent with the intended in-place speed.
- The swing foot clears the ground (ball `z >= 0.18`) and bends the knee. Do
  not swing with a straight leg.
- Lean the torso into the movement direction. Counter-rotate the head slightly.
- Pump the arms opposite the legs, with fists and elbows down.

## Direction convention

Directions are named by the direction of travel. The character keeps facing -Y.

| Name | Travel direction |
|---|---|
| `Fwd` | -Y |
| `Fwd_L` | (-Y +X) normalized |
| `Fwd_R` | (-Y -X) normalized |
| `Left` | +X |
| `Right` | -X |
| `Bwd` | +Y |
| `Bwd_L` | (+Y +X) normalized |
| `Bwd_R` | (+Y -X) normalized |

For diagonal and backward loops, the feet still point mostly forward. Change
the step vector, not the facing.

## Deliverables per group

For each group (Walk and Jog):

1. Eight loop actions named:
   - `Walk_Fwd`, `Walk_Fwd_L`, `Walk_Fwd_R`, `Walk_Left`, `Walk_Right`,
     `Walk_Bwd`, `Walk_Bwd_L`, `Walk_Bwd_R`
   - `Jog_Fwd`, `Jog_Fwd_L`, `Jog_Fwd_R`, `Jog_Left`, `Jog_Right`,
     `Jog_Bwd`, `Jog_Bwd_L`, `Jog_Bwd_R`
2. One GLB per group containing all eight skeleton-only animations.
3. One contact sheet per direction. Front view is acceptable; 3/4 is preferred.
4. A `report.md` with frame counts, contact phases, known defects, and the
   exact render and export command.
5. A loop-seam check. The first and last frame pose difference must be zero or
   negligible.

## Acceptance

A clip is not accepted if:

- feet slide visibly during contact;
- the swing leg stays straight;
- the body has no weight shift;
- the hands are open claws or point sideways;
- the loop seam pops;
- the clip is a renamed or extracted paid asset.
