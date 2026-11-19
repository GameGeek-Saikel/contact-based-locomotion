# Motion matching and learned motion matching

Published methods, their data requirements, and the learned variant. Numbers and parameter names follow the cited sources.

## Motion matching

*For Honor* (Ubisoft, GDC 2016) brought motion matching to commercial games. GameAnim described the selection as "a ridiculously brute-force approach to animation selection": the system evaluates the character's current situation, the future position implied by each candidate, and the future position implied by the input.

- [GameAnim: Motion Matching in Ubisoft's For Honor](https://www.gameanim.com/2016/05/03/motion-matching-ubisofts-honor/)
- [GDC Vault: Motion Matching and the Road Ahead](https://www.gdcvault.com/play/1023280/Motion-Matching-and-the-Road)

### Database

Each clip is sampled at a fixed rate. Every sampled frame stores:

- Skeleton pose.
- Root and simulated bone transforms.
- Velocity.
- Contact phase.
- Clip ID and time.
- Tags.
- Feature vector.

### Features

The reference implementation (Holden's `Motion-Matching` repository) uses 27 locomotion features:

| Group | Dimensions |
|---|---|
| Left foot position | 3 |
| Right foot position | 3 |
| Left foot velocity | 3 |
| Right foot velocity | 3 |
| Hip velocity | 3 |
| Trajectory position (20/40/60 frames) | 6 |
| Trajectory direction (20/40/60 frames) | 6 |

Sampling runs at 60 Hz, so 20/40/60 frames correspond to 0.33/0.67/1.0 s. CBL samples six trajectory segments from 0.2 s to 1.2 s: 0.2, 0.4, 0.6, 0.8, 1.0, and 1.2 s.

Normalize each dimension before comparison:

```text
(x - mean) / std * weight
```

### Search

The reference implementation uses two levels of AABBs: one small box per 16 frames and one large box per 64 frames. A query compares against box distance first and skips to the next box when the bound exceeds the current best. Frames inside a box are compared one by one with squared distance.

UE Pose Search offers three modes: Brute Force, PCAKDTree, and VPTree. PCAKDTree retrieves K neighbors first, then evaluates the full cost.

### Environment-aware features

Environment-aware motion matching (ACM TOG 2025) adds nine environment features to the standard set:

- A 2D elliptical footprint at each of the 20/40/60-frame future positions.
- Distance from each ellipse to obstacles, converted to a cost with a log-barrier penalty.
- A height feature recording the vertical extent of each ellipse, used for low ceilings, jumps, and crouching.

The reference implementation totals 36 features. CBL extends the runtime vector to 57 dimensions: 39 base features plus 18 environment features (6 segments × 3). The default environment weight is 5. Root motion is driven by animation; a separate target trajectory pairs with foot lock.

Source: [Environment-aware Motion Matching](https://ar5iv.labs.arxiv.org/html/2510.22632), DOI 10.1145/3763334.

### Long-horizon queries

Long-horizon motion matching (IEEE Access 2023) evaluates several future levels recursively and minimizes the total distance over the longer interval. The query is corrected by the target path, which handles abrupt changes in speed and direction.

Source: [Long-Horizon Motion Matching](https://hanyang.scholarworks.kr/handle/2021.sw.hanyang/182533), DOI 10.1109/ACCESS.2023.3240589.

### Selection and transitions

Reference implementation parameters:

| Parameter | Value |
|---|---|
| `ignore_range_end` | 20 frames |
| `ignore_surrounding` | 20 frames |
| Search throttle | `search_timer` |

UE Pose Search exposes Pose Jump Threshold Time, Pose Reselect History, Search Throttle Time, Blend Time, and Use Inertial Blend.

Transitions use inertialization: record the offset and velocity of the old pose relative to the new pose, decay the offset by half-life, and keep playing the new clip.

## Learned motion matching

Paper: Holden et al., *Learned Motion Matching*, ACM TOG 39(4), SIGGRAPH 2020. DOI: <https://doi.org/10.1145/3386569.3392440>.
Project page: <https://theorangeduck.com/page/learned-motion-matching>.
Code: <https://github.com/orangeduck/Motion-Matching>.

Three networks replace three components of motion matching. Runtime memory holds the network weights; the animation data stays in the training set.

| Component | Input | Output |
|---|---|---|
| Projector | Normalized query | Projected features and a latent vector |
| Stepper | Features and latent vector | Derivative; `x += dt * dx` |
| Decompressor | Features, latent vector, and root | Bone position, rotation, velocity, contact |

The reference implementation uses 27 features, a 32-dimensional latent vector, and a ReLU MLP. The environment-aware extension uses 36 input features. CBL's LMM design uses the same 57-dimensional vector as its database.

## Industry implementations

| Product | Public facts | Source |
|---|---|---|
| *For Honor* (Ubisoft, 2016) | Brute-force search; trajectory matching; frequent switches; blue/red trajectory debug view | [GameAnim](https://www.gameanim.com/2016/05/03/motion-matching-ubisofts-honor/) |
| *The Last of Us Part II* (Naughty Dog, 2021) | Replaced a traditional animation system with motion matching | [GDC Vault](https://www.gdcvault.com/play/1027118/) |
| EA Sports | *Motion Matching at EA: Five Years Later*: the algorithm is stable; engineering effort goes to data, tools, and performance | [GDC Vault](https://www.gdcvault.com/play/1028821/Animation-Summit-Motion-Matching-at) |
| UE5 Pose Search | Schema and Database; Trajectory and Pose channels; Brute Force, PCAKDTree, VPTree; warping; debug tools | [Epic documentation](https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine) |
| VR heading prediction with MM (Ponton et al., CGF 2022) | A network estimates body heading; heading, speed, and rotation enter the feature vector | [arXiv HTML](https://ar5iv.labs.arxiv.org/html/2209.11478) |
| Environment-aware MM (TOG 2025) | 2D elliptical footprints, obstacle penalty, height feature, 36 features | [arXiv HTML](https://ar5iv.labs.arxiv.org/html/2510.22632) |
| Long-Horizon MM (IEEE Access 2023) | Recursive future levels, minimum total distance, query correction | [ScholarWorks](https://hanyang.scholarworks.kr/handle/2021.sw.hanyang/182533) |

## Design conclusions

- Motion matching selects poses. Foot lock, ground rebasing, and the root motion ledger belong to the animation engineering layer.
- LMM compresses and replaces the database. The database build is the training and regression baseline.
- Database quality sets the ceiling: root motion, simulated bones, contact annotations, mirroring, normalization, and validation form the build pipeline.
- Transitions use inertialization.
- Search rate and pose evaluation rate are independent: search at 30 Hz, evaluate poses at 60 Hz.
- Environment collision enters the cost function through 2D footprints, an obstacle penalty, and a height feature.
- Prediction uses long-horizon queries: multiple future intervals plus query correction.
- Stairs, strafing, and 180° pivots are separate data sets and acceptance scenarios.
