# Animation industry bugs

Published motion matching integration failures, their root causes, and the standard mitigations. The scenario and verification matrices turn these reports into design checks.

## Environment-aware motion matching

ACM TOG 2025, DOI 10.1145/3763334.

- 57 features: 39 query features and 18 environment features.
- The character footprint is a 2D ellipse, generated at the 20/40/60-frame future positions.
- Each candidate computes ellipse-to-obstacle distance and raises cost with a log-barrier penalty.
- Root motion is driven by animation data; a separate target trajectory pairs with foot lock.
- The height feature stores the vertical extent of each ellipse with two scalars, for low ceilings, jumps, and crouching.
- High-level controls: Responsiveness, Continuity, Evasion, and Anticipation.

Source: [arXiv HTML](https://ar5iv.labs.arxiv.org/html/2510.22632).

## Long-horizon motion matching

IEEE Access 2023, DOI 10.1109/ACCESS.2023.3240589.

- Standard motion matching evaluates the current state and the current input; the long-horizon variant searches several future levels recursively.
- The objective minimizes the total distance over the longer interval.
- The query is corrected by the target path, which handles abrupt speed and direction changes.
- The method suits path following, early turning, and early braking.

Source: [ScholarWorks](https://hanyang.scholarworks.kr/handle/2021.sw.hanyang/182533).

## UE5 Pose Search and GASP workflow

- Build the capsule movement model and tune the feel first.
- Record the capsule trajectory and export it.
- Author or correct animation root motion against the capsule trajectory.
- PoseHistory samples every frame; the trajectory input comes from the capsule.
- Character Pose and Continuing Pose are both query sources; 180° pivots are sensitive to both.
- Pose Search exposes Pose Jump Threshold, Reselect History, Search Throttle, and Inertial Blend.

Source: [Epic documentation](https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine).

## Published bugs and mitigations

| Scenario | Symptom | Cause and mitigation | Source |
|---|---|---|---|
| Stair Foot Placement | Character is pulled downward | Foot Placement measures from the capsule plane. Add a simplified collision plane for stairs and complex traces for the stair mesh, or predict the next landing with a Control Rig. | [UE forum](https://forums.unrealengine.com/t/footplacement-doesnt-work-well-on-stairs/2675526) |
| Wall penetration | Skeletal mesh passes through walls | The capsule is the actual collider. Give the mesh a collision channel or enlarge the capsule. UE 5.5 known issue. | [UE forum](https://forums.unrealengine.com/t/motion-matching-mesh-ignores-walls/2264940) |
| First person against walls | Head and camera clip through walls | Use a sphere trace, cancel input, and set the mesh collision channel. | [UE forum](https://forums.unrealengine.com/t/character-clipping-through-walls-game-animation-sample/2542812) |
| Turn in place | Feet slide | AI code rotates the actor directly. Let animation root motion drive the turn and add turn-in-place clips. | [UE forum](https://forums.unrealengine.com/t/motion-matching-turn-in-place-sliding-feet/2266041) |
| Diagonal strafe | Wrong clip at 45° and 135° | Velocity direction differs from input direction. Tune the Heading and Trajectory channel weights and their sampling. | [UE forum](https://unreal2.epic-prod-us2.discourse.cloud/t/motion-matching-pose-search-schema-settings-for-strafing/2004054) |
| Inertialization | Blend shortens and pops | Consecutive switches truncate the transition. Use `a.AnimNode.Inertialization.IgnoreDeficit` and place PoseHistory after Inertialization. | [UE forum](https://forums.unrealengine.com/t/motionmatching/2593002) |
| Pose Search query flip | Query reverses for one frame after a 180° turn | Delta time mismatch between Transform History and Pose History. Direction fixed in 5.6. | [UE forum](https://forums.unrealengine.com/t/posesearch-query-is-flipped-180-degrees-1-frame-after-a-capsule-actor-rotation-happens/2663999) |
| Stop motion | Stop clip snaps back to idle | Add FootSpeed and RootSpeed curves and a PoseSearch phase notify. | [UE forum](https://forums.unrealengine.com/t/how-do-i-make-stop-motions-smoother-with-motion-matching-like-gasp/2679156) |
| Heading and 180° pivot | Wrong left or right pivot | Character Pose versus Continuing Pose, and the trajectory sampling granularity. | [UE forum](https://forums.unrealengine.com/t/motion-matching-heading-channel-issues-with-input-query-pose/2688884) |
| Clamber and montage | Clamber animation conflicts with locomotion | Switch authority between locomotion and montage. Use Coupled mode and event windows. | [UE forum](https://forums.unrealengine.com/t/motion-matching-interfering-with-clamber-animation/1963093) |
| Slope warping | Landing animation pops | Slope warping stacks with the landing animation. Stage the warping target. | [UE forum](https://forums.unrealengine.com/t/slope-warping-breaks-landing-animations/2653928) |
| Root motion alignment | Root motion drifts from the capsule trajectory and feet slide | Finalize the capsule movement model, export the trajectory, and match animation root motion to it. | [UE forum](https://forums.unrealengine.com/t/how-to-perfectly-align-animation-root-motion-with-the-movercomponents-trajectory/2746566) |
| Teleport rotation | Heading after a teleport turns into a rotation | Offset Root Bone rotation mode. Switch between Release and Accumulate on teleport. | [UE forum](https://forums.unrealengine.com/t/topic/2705860) |
| Weapon collision | Physics forces push the character | Multiple physics collision sources. Restrict the weapon to a collision channel or query-only. | [UE forum](https://forums.unrealengine.com/t/character-moving-sideways-only-when-equiping-weapon/2634691) |

## Scenario matrix

| Scenario | Baseline design | Extension |
|---|---|---|
| Stairs up | Embed-then-lift height table | Stair database, stair edges, per-foot complex trace, simplified collision plane |
| Stairs down | Foot release rule | Descent prediction, landing selection, edge foot lock |
| Strafing | Foot and trajectory features | Velocity versus input direction, diagonal and cross-step labels, strafe weight, root bone axis validation |
| Prediction | 0.2–1.2 s query | Long-horizon recursion, query-side collision clipping and wall sliding, input latency compensation |
| Environment collision | Support plane | 2D footprint, height feature, low ceiling, narrow corridor |
| Transitions | Inertialization | PoseHistory order, IgnoreDeficit, truncation on consecutive switches |
| Root motion | MotionLedger | Capsule movement model, trajectory export, authored root motion match |
| Montage | Coupled mode | Authority priority, event windows, suppression of motion matching |
| First person | Capsule | Head, camera, and mesh collision channels; input cancel near walls |
| Data | Contact annotations | FootSpeed, RootSpeed, and Phase curves, PoseSearch notify, mirroring and root bone axis validation |

## Verification matrix

| Area | Checks |
|---|---|
| Data | Stairs, strafing, cross-step, 180° pivot, hard stop, landing, narrow beam, low ceiling |
| Metrics | Foot slide, penetration, floating, root height, IK reach, switch count, search time |
| Search | Environment features, obstacle penalty, long-horizon query, height feature |
| Transitions | PoseHistory order, Inertialization on consecutive switches, montage authority |
| Root motion | Capsule trajectory, root motion authoring, ledger reconciliation |
| Collision | Capsule, mesh, head and camera, weapon channels |
| Replay | Animation state, ledger, transitions, foot lock |

## Evidence scope

| Source | Coverage |
|---|---|
| Environment-aware motion matching paper | Method, features, penalty, high-level controls |
| Long-horizon motion matching abstract | Recursive search and query correction |
| Epic documentation | Pose Search, motion matching, inertialization |
| Epic forums and support replies | Stairs, walls, turning, strafing, transitions, root motion |
| GDC Vault abstracts | *For Honor*, *The Last of Us Part II*, EA Sports |

Further reading: full GDC talks, UE Pose Search, Animation Warping and Foot Placement source, the full long-horizon paper, and DReCon physics-driven animation.

## Conclusions

- Motion matching selects poses. Environment collision and prediction must enter the cost function and the query explicitly.
- Stairs need a simplified collision plane, complex traces, and per-foot support. Foot Placement pulls the character down when it measures from the capsule plane.
- Strafing depends on velocity versus input direction, diagonal labels, and channel weights.
- Transitions need PoseHistory order, an Inertialization truncation policy, and montage authority.
- Root motion needs both the capsule movement model and the animation authoring pipeline.
- First-person view and wall contact need mesh, head, and camera collision channels.
