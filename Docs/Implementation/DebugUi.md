# Debug UI

The showcase debug surface has three parts: the fused HUD, the Pure physics window, and the Pure animation panel. They
read the post-tick state and write only display switches and host settings; none is part of the tick order.

## Showcase HUD and panels

The fused layer draws the full PCMF HUD in the top-left. It shows frame, tick, and tick kind; health and error text;
the log session; body position, yaw, and speed; kernel normal force and per-foot load; displacement and anchor slip;
the applied directive with its active animations, Q16 weights, contact indices, and release ticks; the per-limb plant
readout; applied, proposed, and committed directive ids with state, validity, and lease; the pattern tuple and phase
epoch; body and limb phase bars with contact state; top-k field weights and distances; prediction validity and
per-limb state; anchor error and prediction debt; pose and display correction; contact holes and released anchors;
quality and ledger flags; and contact, support, and frame counts.

The physics layer draws the reduced header, body, directive, kernel, and quality blocks. It does not compute the plan,
pattern, field, prediction, or correction rows. The Pure physics and Pure animation panels are pinned to the top-right
corner of the ImGui work area; a saved window position cannot restore a centered layout. The Pure physics window adds the full SourceClip name, terrain, the
ground-medium combo with the active friction coefficient, total
normal force, per-foot load, displacement, body speed, support contacts, per-foot slip, the strength support force
against its target and the action's support duty, and the same directive and plant readout. Each foot also reports whether the terrain probe hit, whether the stance anchor holds (`lock`), follows
the surface under the animated foot (`follow`), is still loaded but off the surface (`air`), or is free, plus the
mesh-sole gap, the terrain slope, and the foot-to-surface alignment angle.

The animation layer draws the dedicated Pure animation panel instead of the HUD: mode, input, strafe, active
animation, body and limb phase, body speed, pattern, top-k weights, the last dominant transition, the phase epoch, and
health.

## Drive readouts

The per-limb block is the applied force and impulse channel. These are the drive readouts and their meaning:

| Readout | Source | Unit | Meaning |
|---|---|---|---|
| Directive | applied DriveDirective | ids, Q16, ticks | Active animation IDs and weights, the contact index per limb, and the release tick per plant. A missing row contributes zero; weights are not renormalized. |
| Plant clock | LimbClock | ticks | Ticks since the current plant's first loaded tick. It is zero at that tick, monotonic inside the plant, and gates the enable switch at the onset; an early close reports WindupMiss. |
| Remaining impulse | Remaining | 1/65536 kg m/s | The signed net impulse vector the plant has not delivered. It is armed at the enable tick; a reverse lobe raises it above the net, and the last tick takes the remainder. |
| Delivered impulse | Delivered | 1/65536 kg m/s | The signed impulse credited to the body this tick, after the plant-resultant cone. |
| Transition brake | TransitionBrake | 1/65536 kg m/s | The body-level brake impulse this tick, distributed over the loaded plants by normal load and capped at the body momentum. It is not a limb field. |
| Transmission | Transmission | Q0.15 | Delivered net projected on the authored net, over the authored net, reported at close; zero while the plant is open. The cone factor is reported beside it. |
| Clip | per-limb Flags | bits | A clipped impulse and its reason: FrictionClip from the cone, BrakeClipped from the transition brake, or GripDemand when the row demand exceeds the material. |
| Load | NormalLoad | N (1/1024) | Normal load carried by the limb this tick; zero for a swing limb. The friction capacity of the plant is mu times the sum of the normal loads. |
| Traction | Traction | 1/65536 kg m/s | Tangential impulse the static or kinetic cone allows this tick; the drive scales inside it. |
| Slip | Slip | m (1/4096) | Horizontal anchor slip of the plant. SlipRatio = Slip / stride_m is diagnostic; a sliding plant reports AnchorSlip; above the project slip threshold the PCMF releases the anchor. |
| Phase rate | PhaseRate | Q0.15 phase per tick | Achieved speed over stride_m, stored as a per-tick advance. It is clamped by the cadence limit; a clamped plant reports CadenceClamped. |

## Input and display

T cycles the terrain; F1 toggles the HUD in fused and physics and the dedicated panel in animation; R resets the loop,
the world window, and the motion-field labels; Ctrl+Q quits. The fused HUD and the physics panel select the forced
primitive. The physics and animation panels also select the terrain, and the animation panel selects the movement
preset in auto-drive. The camera and the debug previews are display-only.

## Related documents

- [Demo](Demo.md): the layers, controls, flags, and tests.
- [Demo architecture](DemoArchitecture.md): the tick and the body ownership.
- [Project config](../Reference/ProjectConfig.md): the binding and analysis settings.
