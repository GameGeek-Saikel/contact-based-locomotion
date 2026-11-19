# Locomotion transition matrix

## States

- Idle: `Idle_Loop` from UAL1, or a guard idle authored later.
- Walk: `Fwd`, `Fwd_L`, `Fwd_R`, `Left`, `Right`, `Bwd`, `Bwd_L`, `Bwd_R`.
- Jog: `Fwd`, `Fwd_L`, `Fwd_R`, `Left`, `Right`, `Bwd`, `Bwd_L`, `Bwd_R`.

## Transition classes

| Class | Transition | Frames |
|---|---|---:|
| Start | Idle to direction loop | 18–24 |
| Stop | Direction loop to Idle | 18–24 |
| Direction change | Loop A to loop B | 16–24 |
| Pivot in place | 90° or 180° turn | 20–30 |

A direction change covers 56 pairs per gait. The full authored matrix per gait
is 8 starts + 8 stops + 56 changes = 72 clips. Two gaits plus pivots is about
150 clips. It is a separate production batch, not a single authoring pass.

## Priority order

1. Idle to and from the four cardinal Walk directions.
2. Idle to and from the four cardinal Jog directions.
3. Cardinal Walk changes (12).
4. Cardinal Jog changes (12).
5. Idle to and from diagonals (8 Walk, 8 Jog).
6. Diagonal changes (the remaining 32 per gait).
7. Pivots and 180s.

## Naming

- `Walk_Start_Fwd`, `Walk_Stop_Fwd`, `Walk_Change_Fwd_to_Left`
- `Jog_Start_Fwd_L`, `Jog_Stop_Left`, `Jog_Change_Left_to_Bwd_L`
- `TurnLeft_90`, `TurnRight_90`, `Turn180`

Set `Looping=false` on every non-loop clip in the runtime. Do not tag it
`Loop`.

## Contact rules

- A start begins with both feet planted in the idle pose.
- The first moving foot is the lead foot for the travel direction.
- The trailing foot leaves the ground only after the lead foot has contact.
- A stop keeps the support foot planted until the other foot has returned under
  the pelvis. The support foot then settles.
- A direction change pivots on the support foot. The swing foot must clear the
  ground before it crosses the old travel line.
- No transition may end with the feet crossed unless the loop itself starts
  crossed.

## Runtime integration

CBL performs inertialized crossfades at runtime. The Animation Lab's continuous
Walk layer blends the eight direction loops at a shared normalized phase, so a
direction change does not need one authored clip per pair. The runtime still
needs explicit start and stop clips for responsiveness and low-speed foot
placement. Do not rely on a 0.1 s crossfade to hide a foot pop. See the
[Animation Lab](../Testing/AnimationLab.md).
