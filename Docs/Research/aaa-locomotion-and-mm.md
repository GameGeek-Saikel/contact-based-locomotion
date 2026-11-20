# AAA locomotion and motion matching

Motion matching is a retriever, not a motion generator. It selects frames from a database; it never synthesizes a gait. A database without a directional clip cannot produce that direction, so a weak clip library only makes the search return the wrong pose faster and with smoother blending.

## Production order

AAA projects build content before search:

1. Author a directional clip library that covers Start, Loop, Stop, Pivot, and Turn in 8 directions for walk, jog, and sprint.
2. Give every clip root motion, foot contact phases, and sync markers or distance curves.
3. Build the Pose Search or motion matching database from those clips.
4. Select frames at runtime with a query trajectory and pose cost, then blend with inertialization.

## How motion matching selects poses

Epic's documentation describes query-based pose selection:

- The Pose Search Schema defines the query channels.
- The default locomotion schema contains a Trajectory Channel and a Pose Channel.
- The Pose Channel samples the left and right foot bones by default.
- The Database stores poses and features; the runtime selects the closest pose for the query.
- Adding clips to the database increases coverage and fidelity without adding state-machine transitions.

Epic's Game Animation Sample is a full reference implementation. It depends on the animation set, IK Rig and retargeting, Pose Search Databases, and a Motion Trajectory component.

Sources:

- [Motion Matching in Unreal Engine](https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine)
- [Game Animation Sample Project](https://dev.epicgames.com/documentation/en-us/unreal-engine/game-animation-sample-project-in-unreal-engine)

## For Honor

Simon Clavet's GDC 2016 talk describes the core of the system:

- Large volumes of unedited mocap data matched by brute force.
- Runtime comparison of the character's current state with future trajectories.
- Continuous trajectory and pose matching instead of a large set of transitions.
- Visual quality from mocap density and motion coverage, not from transition weights.

Source: [GameAnim: Motion Matching in Ubisoft's For Honor](https://www.gameanim.com/2016/05/03/motion-matching-ubisofts-honor/).

## Lyra directional animation spec

The Lyra locomotion art guidelines define concrete requirements:

- Author all locomotion animations with root motion.
- Encode character, weapon, gait, direction, and the Start/Loop/Stop phase in the asset name.
- Provide Start, Loop, and Stop for every direction; one loop is not enough.
- Give each loop at least two pairs of left/right sync markers.
- A loop does not need to match the Start or Stop clip exactly at its first or last frame.
- Because runtime does not always consume root motion directly, agree on a loop base speed with the animator and scale it in the 0.8–1.3 range at runtime.
- A Stop clip spends roughly the first 50% on the stop; the rest settles into idle, with root motion reaching zero at the end.
- Pivot clips need at least two pairs of left/right markers.
- IK bones `ik_foot_l`, `ik_foot_r`, `ik_hand_l`, and `ik_hand_r` follow their target bones and carry animation data.

Source: [Lyra Locomotion Animation Art Guidelines](https://banming.github.io/GameEngine/Unreal/animation/LyraLocomotionAnimation.html).

## Reference directions from AAA

Three public industry directions informed the animation-system review and the PCMF target. They are high-level references, not implementations CBL has copied.

### The Last of Us Part II: MotionModel and future trajectory

Naughty Dog's GDC 2021 material describes a locomotion intent layer that simulates the desired movement with damped springs per direction and predicts a future trajectory. The key lesson is that the query should represent what the character is trying to do before it is visible, not only the current input. CBL's target replaces the synthetic spring model with the kernel's authority, impulse schedule, support transitions, and traction limits, so the predicted trajectory is force-limited and reachable.

Source: [Naughty Dog at GDC 2021](https://www.naughtydog.com/blog/naughty_dog_at_gdc_2021).

### Red Dead Redemption 2: continuous feature-space blending

The RDR2 reference direction organizes motion in a continuous multi-dimensional feature space (for example angular velocity, linear velocity XY, lateral velocity) and blends/interpolates in that space. The lesson is that a compact basis evaluated by continuous weights can cover direction/speed/style variation without a clip per combination. CBL's target control vector adds kernel dimensions: per-limb force/load, support normal, step height, travel/aim yaw, and phase.

Source: [GDC: Making the believable horses of Red Dead Redemption II](https://gdconf.com/article/hoof-it-to-gdc-and-see-how-red-dead-redemption-2-s-horses-were-brought-to-life/).

### Horizon Forbidden West: torso-facing strafe

The Horizon strafe direction separates torso aim from movement direction and lets the query select a pose that satisfies both. The lesson is to make aim/torso a first-class query channel and solve the upper body independently, rather than hand-authoring a transition graph for every direction and speed. CBL's target adds a torso/aim channel and a lower-body/upper-body split.

Source: [Evolving the Horizon series: animating believable robots and characters](https://gdcvault.com/play/1027894/Evolving-the-Horizon-Series-Animating).

These references are public descriptions and the owner's notes. They do not grant permission to copy proprietary code, animation data, or trained weights; any concrete algorithm needs independent implementation and a legal/licensing review. See [Animation system review](../Architecture/AnimationSystemReview.md) for the design review and approval conditions.

## Foot sliding

UE5 motion matching diagnostics for starts, stops, and pivots define foot sliding as movement distance that does not match animation time. The usual causes are missing planted-foot poses, mismatched distance curves, and insufficient database coverage for stops and turns. Longer blends and inertialization hide the mismatch but do not fix contact.

A directional clip that lacks a support phase shows these symptoms:

- The support foot is not locked in world space.
- Stride length does not match animation time.
- The clip has no contact, down, passing, and up phases.
- The swing foot has no toe clearance.
- The pelvis does not shift over the support foot.

Source: [SEELE: UE5 Motion Matching Starts, Stops, and Pivots](https://www.seeles.ai/resources/blogs/unreal-motion-matching-pose-search-guide).

## Minimum directional coverage

- Walk, jog, and sprint × forward, back, strafe left, and strafe right.
- Start, Loop, and Stop for each combination.
- Pivot, Turn180, and TurnInPlace where the game needs them.
- Root motion, foot contact, and sync markers on every clip.

## Acceptance gates for directional clips

| Check | Criterion |
|---|---|
| Support foot during contact | World-space drift < 1 cm |
| Swing foot | Toe clearance > 2 cm; no sole penetration before landing |
| Pelvis | Center of mass over the support foot; torso counter-balances |
| Displacement | Distance curve and root motion match the velocity curve |
| Loop | First and last pose and foot phase are continuous |
| Sync markers | At least two pairs of left and right foot markers |
| Review | Three-view render plus in-engine foot lock screenshot |

## Hand-keyed vertical slice

Start with one clip and build it in phases:

1. Block `contact`, `down`, `passing`, and `up` for `Walk_StrafeL`.
2. Lock the support foot to a world-space target.
3. Add pelvis shift, torso counter-lean, and opposite arm swing.
4. Render three views frame by frame and check sole contact and sliding.

Extend to a full directional set only after the clip passes the acceptance gates. Do not scale a single blocking pass into nine clips and call it a direction set.

## Asset sources and licenses

In the packs surveyed below, no single CC0 source combines true AAA quality with complete 8-direction locomotion. CC0 locomotion libraries are mostly stylized or forward-only; AAA libraries ship under engine or commercial licenses.

| Source | License | Contents | Note |
|---|---|---|---|
| Quaternius UAL Standard | CC0 | 46 animations; forward walk, jog, and sprint only, no strafe or back loops | The directional clips are missing |
| Quaternius UAL Source / PRO | CC0 (paid) | 120+ animations; the publisher lists locomotion in 8 directions | Closest legal CC0 source for directional locomotion |
| Quaternius UAL 2 Standard / Source | CC0 | 130+ animations focused on combat, parkour, farming, and zombies; 42 in the free tier | Not a primary source for directional locomotion |
| KayKit Character Animations | CC0 | 133 stylized animations including dash front, back, left, and right; no continuous strafe or back locomotion loops | Stylized, not AAA |
| Cinevva Free Animation Library | CC0 clips derived from Quaternius UAL | 260 clips; online retargeting; GLB export requires a Standard or Pro plan | Availability depends on the service and account |
| CMU Motion Capture Database | Not CC0; commercial use allowed, resale of the data is not | 2,605 trials of real mocap with walking, running, and turning | Usable after retargeting |
| Epic Game Animation Sample | Unreal Engine license, not CC0 | 500+ AAA animations | Highest quality; not a CC0 asset |
| Mixamo | Adobe royalty-free, not CC0 | Includes strafe and back clips; redistribution terms need review | Not a CC0 baseline |

Key facts:

- CC0 is a copyright license, not a price. A paid pack can still be CC0 and legal to use.
- For Quaternius UAL, the free Standard tier omits the directional clips that the Source and PRO tiers include.

Sources:

- [Quaternius Universal Animation Library](https://quaternius.com/packs/universalanimationlibrary.html)
- [Quaternius UAL for Godot](https://store.godotengine.org/asset/quaternius/universal-animation-library/)
- [KayKit Character Animations](https://kaylousberg.com/game-assets/character-animations)
- [Cinevva Free Animation Library](https://app.cinevva.com/tools/animations)
- [CMU Motion Capture Database](http://mocap.cs.cmu.edu/)
- [Epic Game Animation Sample license note](https://www.cgchannel.com/2024/06/get-500-free-game-ready-animations-for-use-in-unreal-engine/)
- [Mixamo FAQ](https://helpx.adobe.com/creative-cloud/faq/mixamo-faq.html)

## Clean-room reproduction

A public viewer is a visual reference only. Do not unpack, rename, or reuse Source animations, meshes, or keyframe data from a viewer package.

Allowed:

- Watch a public viewer and record timing, direction, contact phase, and transition structure.
- Re-pose keyframes on the UAL1 skeleton and author root motion and foot targets.
- Use free CC0 clips under their license.

Not allowed:

- Extract paid Source animations from PCK, GLB, or FBX files and rename them.
- Copy keyframe data, curves, or meshes from Source.
- Add paid viewer assets to a public repository.

Capture the reference before rebuilding an 8-direction set:

1. Idle to a start in each of the eight directions.
2. Foot and torso poses in each directional loop.
3. Direction A to direction B transitions.
4. Braking from each direction to idle.
5. 45°, 90°, 135°, and 180° turns or pivots.

## References

- Epic, [Motion Matching in Unreal Engine](https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine)
- Epic, [Game Animation Sample Project](https://dev.epicgames.com/documentation/en-us/unreal-engine/game-animation-sample-project-in-unreal-engine)
- [Lyra Locomotion Animation Art Guidelines](https://banming.github.io/GameEngine/Unreal/animation/LyraLocomotionAnimation.html)
- GameAnim, [Motion Matching in Ubisoft's For Honor](https://www.gameanim.com/2016/05/03/motion-matching-ubisofts-honor/)
- SEELE, [UE5 Motion Matching Starts, Stops, and Pivots](https://www.seeles.ai/resources/blogs/unreal-motion-matching-pose-search-guide)
- Ubisoft La Forge, [Learned Motion Matching](https://dl.acm.org/doi/10.1145/3386569.3392440)
- Daniel Holden, [Motion-Matching reference implementation](https://github.com/orangeduck/Motion-Matching)
- Ubisoft, [La Forge Animation Dataset](https://github.com/ubisoft/ubisoft-laforge-animation-dataset)
