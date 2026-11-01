# CBL Clean-Room Locomotion Production Brief

Status: fallback / historical. The full UAL1 and UAL2 packs are installed and
CC0. Native eight-way Walk comes from UAL2; native eight-way Jog and Crouch come
from UAL1. Use this brief only when a clip still has to be authored by hand.

## Non-negotiable boundary

- The installed UAL1.glb and UAL2.glb are CC0 and may be used, modified and
  shipped. Do not extract data from unrelated paid packs or the old viewer PCK.
- Public viewer screenshots under Build/out/dev/reference are observation references only.
- The shipped asset must be authored on the CBL/UAL1 skeleton by us.
- Do not call the result "Source", "Quaternius", or any paid asset name.

## Skeleton facts (UAL1.glb)

- Armature object: Armature, root at origin, Z up.
- Character faces -Y. Character left is +X. Character right is -X.
- Rest ball positions: L (0.089, -0.113, 0.015), R (-0.089, -0.113, 0.015).
- Rest ankle (calf tail): L (0.089, 0.036, 0.104), R (-0.089, 0.036, 0.104).
- Rest wrist (lowerarm tail / hand head): L (0.739, 0.065, 1.441), R (-0.739, 0.065, 1.441).
- Rest shoulder (upperarm head): L (0.192, 0.065, 1.441), R (-0.192, 0.065, 1.441).
- hip head: L (0.089, -0.001, 0.932), R (-0.089, -0.001, 0.932).

## IK recipe that works

Legs:
- Add IK constraint to foot_l/foot_r.
- Target: empty at the ball (foot tail), chain_count=3 (thigh, calf, foot).
- Pole target: knee + (0, -0.6, 0), pole_angle = -90 degrees for both sides.
- This puts the ball exactly on target and bends the knee forward.
- Keep the ball target z at 0.015 for planted contact; raise it to 0.20-0.30 for swing.

Arms:
- Add IK constraint to lowerarm_l/lowerarm_r.
- Target: empty at the wrist, chain_count=2 (upperarm, lowerarm).
- Pole target: (sign * 0.10, 0.10, 1.02), pole_angle = -90 degrees for both sides.
- Wrist targets in front of chest: x about +/-0.16, y about -0.18 to -0.36, z about 1.22 to 1.30.
- This produces elbows down and hands in front. Do not use world-space copy rotation on the hand: it makes the hands point sideways.

Hands:
- Curl all finger bones with local X = -65 degrees. This makes a fist.
- Thumb bones can use X = -35 degrees.
- Fingers use index_01/02/03, middle_01/02/03, ring_01/02/03, pinky_01/02/03, thumb_01/02/03 with _l/_r suffix.

Body:
- root bone location is used for weight shift and bob. World axes are close to root local axes.
- spine_03 local X = forward lean (positive leans forward, -Y).
- spine_03 local Z = side lean (positive leans character-right/-X; use negative to lean left/+X).
- spine_03 local Y = twist.
- pelvis has the same convention.
- Head local X = nod, Z = side tilt, Y = turn.

## Stride / cadence calibration

Measured from the free UAL1 clips in Blender (in-place, ball positions):

- Walk_Loop: 32 frames, ball travel range 0.81 m, stance travel about 0.5 m.
- Jog_Fwd_Loop: 22 frames, ball travel range 1.45 m, stance travel about 0.74 m.
- Sprint_Loop: 16 frames, ball travel range 1.32 m.

Use Walk 32 frames and Jog 22 frames. A 32-frame jog with 0.4 m foot travel will slide at runtime; it is only a blockout, not a speed-correct loop. For lateral/backward directions, scale the travel axis accordingly and document any unreachable stride instead of hiding it.

## Authoring method

- 60 Hz scene.
- Walk loops: 32 frames. Jog loops: 22 frames. Frame 0 and frame N must be identical.
- Key poses at 4-6 frame intervals. Use Bezier interpolation for body, but avoid overshoot on planted feet.
- Use 8-12 keys per loop, not 5.
- Every planted foot must have a contact phase: ball z == 0.015 and x/y drift consistent with the intended in-place speed.
- Swing foot must clear the ground (ball z >= 0.18) and the knee must bend; do not swing with a straight leg.
- Torso must lean into the movement direction and the head must counter-rotate slightly.
- Arms pump opposite the legs. Fists, elbows down.

## Direction convention

Directions are named by the direction of travel while the character keeps facing -Y:

- Fwd: -Y
- Fwd_L: (-Y +X) normalized
- Fwd_R: (-Y -X) normalized
- Left: +X
- Right: -X
- Bwd: +Y
- Bwd_L: (+Y +X) normalized
- Bwd_R: (+Y -X) normalized

For diagonal and backward loops, feet still point mostly forward; do not rotate the whole character. The step vector changes, not the facing.

## Required deliverables per group

For each group (walk, jog):

1. Eight loop actions named:
   - Walk_Fwd, Walk_Fwd_L, Walk_Fwd_R, Walk_Left, Walk_Right, Walk_Bwd, Walk_Bwd_L, Walk_Bwd_R
   - Jog_Fwd, Jog_Fwd_L, Jog_Fwd_R, Jog_Left, Jog_Right, Jog_Bwd, Jog_Bwd_L, Jog_Bwd_R
2. One GLB per group containing all eight skeleton-only animations.
3. One contact sheet per direction (front view is acceptable; 3/4 preferred).
4. A report.md with frame counts, contact phases, known defects, and the exact render/export command.
5. A loop-seam check: first and last frame pose difference must be zero or negligible.

## Reference material

- Build/out/dev/reference/Jog_<dir>_sheet.png and per-frame PNGs.
- Build/out/dev/reference/all_directions_sheet.png
- Walk directional reference is not available in the public viewer; Walk must be designed from the same directional logic at a slower cadence, not copied.

## Working reference implementation

- Build/out/dev/procedural_ik/jog_left_ik4.py
- Build/out/dev/procedural_ik/jog_left4/contact_sheet.png

Copy and adapt it. Do not modify the original UAL1.glb.

## Acceptance

A clip is not accepted if:

- feet slide visibly during contact;
- swing leg stays straight;
- body has no weight shift;
- hands are open claws or point sideways;
- loop seam pops;
- clip is a renamed/extracted paid asset.
