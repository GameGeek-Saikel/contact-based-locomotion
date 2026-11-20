# Performance budget

Performance metrics, budgets, and measured ranges for the kernel and the animation runtime.

The displacement layer is the project's contribution and the performance claim. The animation layer is a borrowed demo stack; its search and pose cost are reported separately and must not be read as kernel cost. See [Positioning](../Architecture/Positioning.md) and [Borrowed components](BorrowedComponents.md).

## Kernel versus borrowed stack

| Part | Ownership | Cost driver |
|---|---|---|
| Contact, authority, impulse, energy, integration, collide-and-slide | CBL kernel | Contact, probe, and collision primitive count; contact set size |
| Motion Matching search, pose evaluation, transitions | Borrowed animation stack | Database size, feature count, search rate, clip count |
| Foot lock, grounding, display rebase | Borrowed animation stack | Probe count and IK chains |
| Coupling contract and ledger | CBL coupling layer | Channel count (up to eight) and tick |

The kernel has no neural network, no model weights, no training data, and no inference. Its cost does not grow with an animation database or a model. The animation search cost does grow with the database; that is one reason the motion adaptation target aims to reduce database dependence.

## Metrics

| Metric | Content |
|---|---|
| A-1 | CPU time per locomotion step |
| A-2 | Collision query and sweep counts |
| A-3 | Per-tick allocations and state writes |
| A-4 | Contact probe count and force-aggregation time |

## Displacement layer

| Path | Per-character budget |
|---|---|
| Humanoid, common | 0.07-0.15 ms |
| Complex (slide, climb, multi-leg) | 0.15-0.35 ms |
| Large creature (contact QP) | 0.12-0.25 ms |

## Animation layer

Borrowed baseline. Do not read these costs as CBL's contribution.

| Item | Budget |
|---|---|
| Motion Matching search | 0.2-0.8 ms |
| Pose evaluation | 0.1-0.3 ms |
| Foot lock and rebase IK | 0.05-0.2 ms |
| Display grounding | 3-7 rays per foot per tick: 3 probe points, a retest after aligning to the slope normal, a retest after lift, and forward clearance; at most 2 two-bone IK solves |
| Root motion and ledger | < 0.05 ms |
| Shape snapshot | 0.05-0.1 ms |
| Animation microbenchmark | `Benchmarks/AnimationBench.cpp` (target `CBLAnimationBench`, synthetic database, report only) |

## Reference measurements

The following ranges come from one reference host. Use them for order-of-magnitude comparison, not as CI thresholds. Re-measure with real assets, LODs, and multiple characters.

### Animation microbenchmark

Synthetic database: 222 frames, 3 clips, 2 feet. RelWithDebInfo, MSVC 14.51. The large database copies the fixture clips 16 times: 3552 frames, 48 clips.

| Item | 222 frames | 3552 frames |
|---|---|---|
| Database build | 0.60-0.73 ms per build | Built once after copying |
| AABB search, no long horizon | 11.0-11.5 us per search | 85-95 us per search (1276 of 3552 frames evaluated) |
| AABB search, long horizon (beam 8, depth 3) | - | 1.26-1.40 ms per search (3532 of 3552 frames evaluated) |
| Single tick (search + pose + foot lock/rebase) | 6.0-7.1 us | 38-43 us |

These figures use the 57-dimensional feature layout with 6 trajectory segments. Runs vary by about 10%.

Long-horizon search evaluates almost every frame because the horizon term raises candidate cost, so the basic-feature box lower bound cannot prune the tree. This is inherent to the mode. If a host needs a strict budget, lower `LongHorizonDepth` or `LongHorizonBeam`, or search less often.

`CBLDemo` with the real UAL library (3621 frames, `EnableLongHorizon=true`) takes 160-190 us per search on average and 300-440 us at peak. The `--trace-mm` `us=` field reports these values.

### Animation runtime

`MotionRuntime::Tick` with the real UAL library takes about 0.03 ms per tick, including pose evaluation, the continuous direction layer, transitions, and the report.

The Animation Lab headless scene takes 30-38 us per tick on the course terrain (33-38 us MSVC dev, 30-31 us clang RelWithDebInfo) and 18-21 us on the flat scene. A 3000-frame headless run takes about 0.65 s, including about 0.56 s of asset and database startup.

### Fused Demo

Single tick in the default Demo: MSVC dev build, 60 Hz, animation and kernel displacement, headless wall clock divided by frame count.

| Scene | Move | Query | Runtime | Pose | Ground | Contacts | Total |
|---|---|---|---|---|---|---|---|
| flat | 6.9-7.6 us | 3.5-3.6 us | 6.6-6.7 us | 2.3-2.5 us | 4.0-4.3 us | 7.5-7.6 us | 31-33 us |
| course | 31-38 us | 10.9 us | 43-54 us (10 Hz search average) | 2.7-2.9 us | 4.0-5.1 us | 8.0-8.6 us | 108-113 us |

`move` is the kernel step, `query` is query assembly, `runtime` is search plus pose advance, `pose` is display pose copy and transition, `ground` is display grounding, and `contacts` is contact sampling and write-back. `--trace-timing` prints these segments every 120 ticks.

On the flat scene the kernel step is about 12 us and animation about 20 us. On the course scene the kernel step is about 45 us and animation about 60 us, including the 10 Hz search average. The course total is within the 0.07-0.15 ms A-1 budget for a common humanoid.

### Cost drivers

- Kernel `move` scales with primitive count. The course scene has 64 triangles and 25 boxes; the flat scene has one box. Disabling the kernel triangles drops `move` from about 32 us to 10-15 us.
- Motion Matching search dominates course runtime. It runs at 10 Hz and costs 160-190 us per search.
- The pose layer uses a translation-only fast path when the Coupling correction has no yaw residual below 1e-6 rad. Corrections with yaw run a full recompute.
- Reference geometry stores triangle AABBs at insert time, and the capsule sweep tests the union AABB once before exact intersection.
- The runtime validates the motion database once on load. `Tick` reads the cached valid flag instead of scanning every frame.

## Comparison with learned motion

No learned-motion baseline is measured in this repository. The comparison this page supports is narrower:

- CBL's displacement layer has no training step, no network weights, no GPU inference, and no per-character learned policy.
- Its cost is fixed per tick and scales with contacts and geometry, not with a database or model.
- A learned animation or motion system may produce higher pose fidelity; that is a different cost and a different claim.

Use like-for-like movement generation when comparing. Do not compare a kernel step with a full neural animation pipeline and call the difference a speedup.

## Demo host-side practices

| Item | Practice |
|---|---|
| Database validation | One `MotionDatabase::IsValid()` on load; the tick reads a cached flag |
| Continuous direction layer | Sample local TRS for 4 directions; run one `ComputeGlobals` after blending |
| Query transform | Cache the character yaw sin/cos once per tick; merge environment proxies and predicted obstacles into one box traversal |
| Query load throttling | `MotionRuntime::MaySearchThisTick`, 10 Hz refresh, per-tick during turns; skip environment proxies and trajectory prediction when the continuous layer does not search |
| Scene ray prefilter | Cache triangle normals and XZ/Y bounds; range-reject before barycentric tests |
| Display pose | Reuse `LabApp::DisplayPose` vector capacity to avoid per-tick heap allocation |
| Recording summary | Incremental per-sample statistics; do not rescan the CSV every 2 s |
| Asset loading | RM turn clips load nodes and animations only; `--rm` reuses the main asset |

## Memory

| Item | Content |
|---|---|
| Database | Frame count x (pose + features + contacts) |
| LMM | Network weights |
| Snapshot | `CblCollisionSnapshot`: 37,928 B |
| Replay frame | 24 B plus animation state |

## Measurement tools

| Tool | Content |
|---|---|
| `Bench` | Step cost, AoS throughput, multi-thread scaling, contact load |
| `CBLAnimationBench` | Animation database build, AABB search, long-horizon search, single-tick pose pipeline |
| [Testing](../Testing/README.md) | A-1 to A-4 measurements |
| Demo | `--fixed-dt`, `--trace-mm`, `--trace-timing`, `--trace-contact` |

## Optimization order

1. Reduce sweep shapes and probe counts.
2. Lower search rate and pose-evaluation LOD.
3. Compress the database and replay state.
4. Share poses for distant characters.
