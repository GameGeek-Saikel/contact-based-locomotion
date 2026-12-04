# Locomotion transition matrix

This page lists the transition classes the locomotion set needs, their production priority, their naming, and the contact rules every transition clip obeys.

**Borrowed reference.** The matrix describes authoring data for the borrowed clip backend; the runtime blends it as the reference lab documents. The phase that crosses a transition is defined in [Phase model](../Architecture/PhaseModel.md).

## States

- Idle: `Idle_Loop` from UAL1, or a guard idle authored later.
- Walk: `Fwd`, `Fwd_L`, `Fwd_R`, `Left`, `Right`, `Bwd`, `Bwd_L`, `Bwd_R`.
- Jog: the same eight directions.

## Transition classes

| Class | Transition | Frames |
|---|---|---:|
| Start | Idle to a direction loop | 18-24 |
| Stop | Direction loop to Idle | 18-24 |
| Direction change | Loop A to loop B | 16-24 |
| Pivot in place | 90 or 180 degree turn | 20-30 |

A direction change covers 56 pairs per gait. The full authored matrix per gait is 8 starts + 8 stops + 56 changes = 72 clips; two gaits plus pivots is about 150 clips. That is a separate production batch, not one authoring pass.

## Priority order

1. Idle to and from the four cardinal walk directions.
2. Idle to and from the four cardinal jog directions.
3. Cardinal walk changes (12).
4. Cardinal jog changes (12).
5. Idle to and from the diagonals (8 walk, 8 jog).
6. Diagonal changes (the remaining 32 per gait).
7. Pivots and 180s.

## Naming

- `Walk_Start_Fwd`, `Walk_Stop_Fwd`, `Walk_Change_Fwd_to_Left`.
- `Jog_Start_Fwd_L`, `Jog_Stop_Left`, `Jog_Change_Left_to_Bwd_L`.
- `TurnLeft_90`, `TurnRight_90`, `Turn180`.

Set `Looping=false` on every non-loop clip in the runtime and do not tag it `Loop`.

## Contact rules

- A start begins with both feet planted in the idle pose.
- The first moving foot is the lead foot for the travel direction.
- The trailing foot leaves the ground only after the lead foot has contact.
- A stop keeps the support foot planted until the other foot has returned under the pelvis; the support foot then settles.
- A direction change pivots on the support foot, and the swing foot clears the ground before it crosses the old travel line.
- No transition ends with the feet crossed unless the loop itself starts crossed.
- A transition changes pose and nothing else: the plant, its limb clock, and the phase rate cross it unchanged.

## Runtime integration

The runtime crosses a transition with the plant, limb clock, and phase rate unchanged. It does not blend contact rows
across a transition; the next clip's rows start on their own contact windows. See the [UAL asset map](UALAssetMap.md).
