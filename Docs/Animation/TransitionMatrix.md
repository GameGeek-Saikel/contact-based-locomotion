# Locomotion Transition Matrix

## States

- Idle (UAL1 Idle_Loop, or a guard idle authored later)
- Walk: Fwd, Fwd_L, Fwd_R, Left, Right, Bwd, Bwd_L, Bwd_R
- Jog: Fwd, Fwd_L, Fwd_R, Left, Right, Bwd, Bwd_L, Bwd_R

## Transition classes

1. Start: Idle -> direction loop, 18-24 frames.
2. Stop: direction loop -> Idle, 18-24 frames.
3. Direction change: loop A -> loop B, 16-24 frames (56 pairs per gait).
4. Pivot in place: 90/180 degree turn, 20-30 frames.

Full authored matrix per gait is 8 starts + 8 stops + 56 changes = 72 clips.
Two gaits plus pivots is roughly 150 clips. This is a separate production batch,
not a single authoring pass.

## Priority order

1. Idle <-> Walk cardinal four.
2. Idle <-> Jog cardinal four.
3. Walk cardinal changes (12).
4. Jog cardinal changes (12).
5. Idle <-> diagonals (8 walk + 8 jog).
6. Diagonal changes (remaining 32 per gait).
7. Pivots and 180s.

## Naming

- Walk_Start_Fwd, Walk_Stop_Fwd, Walk_Change_Fwd_to_Left
- Jog_Start_Fwd_L, Jog_Stop_Left, Jog_Change_Left_to_Bwd_L
- TurnLeft_90, TurnRight_90, Turn180

All non-loop clips should have Looping=false in the runtime and must not be
tagged Loop.

## Contact rules

- A start begins with both feet planted in the idle pose.
- The first moving foot is the lead foot for the travel direction.
- The trailing foot leaves the ground only after the lead foot has contact.
- A stop keeps the support foot planted until the other foot has returned under
  the pelvis; then the support foot settles.
- Direction changes pivot on the support foot; the swing foot must clear the
  ground before it crosses the old travel line.
- No transition may end with the feet crossed unless the loop itself starts
  crossed.

## Current authored template

- Build/out/dev/locomotion/transitions/jog_left_start/Jog_Left_Start.glb
  (18 frames, idle -> Jog_Left contact pose, 60 Hz)
- Build/out/dev/locomotion/transitions/jog_left_stop/Jog_Left_Stop.glb
  (20 frames, Jog_Left contact pose -> idle, 60 Hz)
- Contact sheets next to each GLB.

These are hand-keyed IK poses: idle -> weight shift -> lead foot plant ->
trailing foot swing -> guard. They are the template for the remaining 15
start/stop clips.

## Integration note

CBL already performs inertialized crossfades at runtime. The Animation Lab's
continuous Walk layer blends the eight direction loops at a shared normalized
phase, so direction changes no longer need one authored clip per pair; the
runtime still needs explicit start/stop clips for responsiveness and low-speed
foot placement. Do not rely on a 0.1 s crossfade to hide a foot pop.
