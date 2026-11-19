# Animation engineering

Published techniques for combining code-driven displacement with animation data: simulated bones, foot lock, inertialization, stair contact, root motion authoring, and engine update order.

## Code-driven and data-driven displacement

Daniel Holden splits the problem into two objects:

| Object | Role | Source of movement |
|---|---|---|
| Simulation object | World-space physics proxy | Code, input, physics |
| Character entity | Visible character | Animation data |

Production techniques:

| Technique | Approach |
|---|---|
| Trajectory matching | Motion matching queries with the simulation object's future trajectory |
| Direct sync | Align the character to the simulation object every frame |
| Damped correction | Move the character toward the simulation object with a half-life; tune position and rotation separately |
| Velocity clamp | Limit the correction by a fraction of character speed |
| Deviation clamp | Cap position and angle deviation |
| Foot lock and IK | Anchor the support foot to a world point; solve IK to reach it |

Source: [Code vs Data-Driven Displacement](https://theorangeduck.com/page/code-vs-data-driven-displacement).

### Simulated bone

Holden's construction:

1. Take the upper spine bone and project it to the ground.
2. Smooth the position with a Savitzky-Golay filter.
3. Take the hip forward vector, project it to the ground, and smooth it.
4. Convert the result to a rotation about the vertical axis.
5. Use it as the skeleton root or simulated bone.

Purpose: make the root motion style of the animation data match a code-driven simulation object.

### Foot lock

1. The foot enters contact; record the contact point.
2. The inertializer blends from the animated foot to the fixed contact point at zero velocity.
3. Contact ends; blend back to the animated foot.
4. Unlock when the distance between the locked point and the animated foot exceeds a threshold.
5. Drive the toe and heel to the locked point with two-bone IK.
6. Add ground penetration prevention and toe bend.

Source: [Code vs Data-Driven Displacement](https://theorangeduck.com/page/code-vs-data-driven-displacement).

### Inertialization

GDC 2018 *Inertialization: High-Performance Animation Transitions in Gears of War* introduces offset-and-velocity transitions:

1. Record the offset and velocity of the old pose relative to the new pose at the switch.
2. Decay the offset by half-life.
3. Integrate velocity difference into the offset.
4. Keep playing the new pose.

UE node: `FAnimNode_Inertialization`. Reference functions: `inertialize_pose_transition` and `inertialize_pose_update`.

Source: <https://gdcvault.com/play/1025331/>

#### Transition order and truncation

| Item | Implementation |
|---|---|
| PoseHistory position | Inertialization runs before PoseHistory; the history records the final pose |
| Consecutive switches | `a.AnimNode.Inertialization.IgnoreDeficit` controls transition truncation |
| BlendTime | Shorten it as search rate and switch frequency rise |
| 180° pivot | Select Character Pose or Continuing Pose per channel; PoseHistory samples every frame |

Sources: [UE forum: Motion Matching](https://forums.unrealengine.com/t/motionmatching/2593002), [UE forum: heading channel](https://forums.unrealengine.com/t/motion-matching-heading-channel-issues-with-input-query-pose/2688884).

### Stairs and foot placement

Foot Placement measures from the capsule plane, so stairs pull foot targets downward. Production approach:

1. Place a simplified collision plane below the stair to anchor the capsule and Foot Placement.
2. Put the stair mesh on a complex trace channel.
3. Trace from the toe and heel of each foot separately and take the actual support surface.
4. Judge stair edges with separate points on the front and back of the sole.
5. On descent, predict the next landing and release the foot lock before switching support.

Source: [UE forum: Foot Placement on stairs](https://forums.unrealengine.com/t/footplacement-doesnt-work-well-on-stairs/2675526).

### Root motion authoring

UE Game Animation Sample workflow:

1. Build the capsule movement model and tune the feel.
2. Record the capsule trajectory and export it.
3. Author or correct animation root motion against the capsule trajectory.
4. At runtime the capsule drives the trajectory and animation root motion enters the ledger.

Source: [UE forum: aligning root motion with the mover trajectory](https://forums.unrealengine.com/t/how-to-perfectly-align-animation-root-motion-with-the-movercomponents-trajectory/2746566).

### Motion warping and distance matching

| Technique | Effect | Source |
|---|---|---|
| Motion Warping | Modify root motion so the clip's end position and heading align with a target | [Epic documentation](https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-warping-in-unreal-engine) |
| Distance Matching | Align clip playback with the distance traveled or remaining | [Epic documentation](https://dev.epicgames.com/documentation/en-us/unreal-engine/distance-matching-in-unreal-engine) |

Order of operations: select the clip, apply warping or distance matching, update the root motion ledger, resolve foot lock, then solve IK.

### Engine timing

| Engine | Timing |
|---|---|
| UE | Animation and movement in `TG_PrePhysics`; final position queries in `TG_PostPhysics` |
| Unity | `Animate Physics` locks animation to the fixed step; otherwise animation runs between `Update` and `LateUpdate` |
| Godot | `mixer -> modifiers -> skeleton`; one deferred update |

Common pattern: one-way update with a one-frame delay.

## Design conclusions

- Fuse code and animation displacement through bounded correction.
- Align both motion styles with a simulated bone.
- Use foot lock to stabilize the foot during support.
- Use inertialization for transitions; record the final pose in PoseHistory; use IgnoreDeficit for consecutive switches.
- Separate animation search rate from pose evaluation rate.
- Update in one direction with a one-tick delay.
- On stairs, combine a simplified collision plane, complex traces, and per-foot queries.
- Author root motion against the capsule trajectory and record it in the Coupling ledger.

The bug scenarios that follow from these techniques are cataloged in [Animation industry bugs](animation-industry-bugs.md).
