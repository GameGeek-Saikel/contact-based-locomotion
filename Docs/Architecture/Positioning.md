# Positioning

CBL makes contact displacement the authored quantity. A movement designer writes one signed contact row per animation,
part, and contact index; a deterministic kernel turns the active rows into body velocity after load, friction,
gravity, and collision. Speed is the integral of the delivered net impulse, not a target the controller servos toward.

## The claim

| Question | CBL's answer |
|---|---|
| Where does movement come from? | The signed contact impulse of the active rows, after the load, the cone, gravity, and collision. No target speed. |
| How does a designer build a technique? | Per animation, per part, per contact index: `friction`, `onset`, `impulse`, `shape`. |
| Why per animation? | The animation carries the gait and direction identity; its rows carry the push. The PCMF selects and blends animations by Q16 weights. |
| How does the body stop? | The transition brake: one medium gravity on a grounded no-input or intent-direction-change tick, distributed by load, capped at `m|v|`, served before the drive. |
| What does the animation own? | Pose, phase, the contact plan, anchors, and the proposed directive. It reads the force; it never writes body state or force. |
| What is accounted? | Height, facing, collision slide, and the display root. Each has one writer, one budget, and one fallback. |

## What it is not

- Not a target-speed controller. No layer holds a speed setpoint or a speed servo.
- Not root-motion playback. The animation's root delta is a report and a correction source, not a body write.
- Not a learned policy. The kernel has no network, weights, training data, or per-character policy.
- Not a general rigid-body simulator. The body is upright and yaw-only; the load is quasi-static; flight, fall, and
  contact torque are out of scope.
- Not a presentation-first stack. The animation can diverge in pose without changing the body; the body is the
  authoritative displacement.

## The evidence

- The kernel is the only writer of horizontal position and velocity; the animation and the coupling write neither.
- The row is data; the kernel has no clip name, no bone name, and no state table.
- The transition brake and the drive share one cone; the brake is served first.
- The energy ledger books every source and loss in channel order and closes within its work quantum.
- The fixed-point drive path is bitwise; the PCMF is replay-deterministic by decision record.

## The boundary

The physical channels are horizontal position, horizontal velocity, contact, and load. Height is an accounted support
plan, facing is an accounted turn channel, collision slide is accounted, and the display root is a render-only residual.
See [Claim boundary](ClaimBoundary.md) for the writer, budget, and fallback of each.

## Related documents

- [Overview](Overview.md): the layers and the data model.
- [Drive model](DriveModel.md): the drive channel and the invariants.
- [Claim boundary](ClaimBoundary.md): the physical and accounted channels.
- [Drive numbers](DriveNumbers.md): the gates.
