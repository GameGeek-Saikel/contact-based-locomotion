# Performance budget

Performance metrics, target budgets, and reference measurements for the kernel and the PCMF.

The kernel is the project's implemented performance claim. The PCMF is the target animation architecture; its character-count and animation-CPU numbers are a future planning reference, not a gate or a measured result. The reference Motion Matching backend is a comparison baseline and is not part of the target cost model.

## Ownership

| Part | Ownership | Cost driver |
|---|---|---|
| Contact, authority, impulse, energy, integration, collide-and-slide, height/facing | CBL kernel | Contact, probe, and collision primitive count; contact set size |
| Field weights, pose decode, contact solve, force response, report | PCMF | K primitives, joint/basis dimension, contact count, solve iterations |
| Contract, prediction, correction, ledger | Coupling | Channel count (up to eight) and tick |

The kernel has no neural network, no model weights, no training data, and no inference. Its cost does not grow with an animation database or a model. The PCMF has no per-character database search; its cost grows with the compact field and the skeleton, not with clip count.

## Metrics

| Metric | Content |
|---|---|
| A-1 | CPU time per locomotion step |
| A-2 | Collision query and sweep counts |
| A-3 | Per-tick allocations and state writes |
| A-4 | Contact probe count and force-aggregation time |
| A-5 | PCMF field/solve cost, FK passes, contact probes, p50/p95/p99 |
| A-6 | 100-character crowd throughput, shared field, LOD, determinism |

## Kernel budget

| Path | Per-character budget |
|---|---|
| Humanoid, common | 0.07-0.15 ms |
| Complex (slide, climb, multi-leg) | 0.15-0.35 ms |
| Large creature (contact QP) | 0.12-0.25 ms |

Kernel cost includes contact/probe work and integration. It excludes animation, rendering, and GPU skinning.

## PCMF budget

The field/solve planning reference is 1.5 ms of **animation CPU** for 100 characters at 60 Hz, or 15 us/character/tick. It excludes the planner, kernel, rendering, and GPU skinning; the LOD and quality level must be declared. It is not a hard gate.

| Stage | Budget per character per tick |
|---|---:|
| Query/control | 1 us |
| Field weights | 4 us |
| Pose decode + transition | 3 us |
| Contact solve + IK | 4 us |
| FK/report | 2 us |
| Slack | 1 us |
| **Field/solve total** | **15 us** |

| Aggregate | Target |
|---|---|
| 100 characters, field/solve animation CPU p95 | <=1.5 ms; planning reference |
| 100 characters, field/solve p99 / worst | <=2.0 ms / <=2.5 ms; planning reference |
| Field memory | one shared copy <=2 MB |
| Per-character state | <=64 KB after compaction |
| FK passes/tick | 1 |
| Per-tick heap allocation | 0 |
| Field search | none; O(K) weights, O(Jd) decode |
| Data planning reference | <=20 cycles / 300 key poses / 2 MB; 95% valid-cell fraction; not a gate |

LOD may lower field top-k, pose rate, or swing/contact detail for distant characters. The kernel tick stays at 60 Hz; contact/probe detail may be tiered. Jobs are deterministic and staggered so 100 characters never perform the same expensive update in one tick. See the end-to-end section for the crowd allocation and contact capacity.

### Planner planning reference

The planner is not in the field/solve table. A planning reference budget is 1-2 us/character/tick amortized: near tier replans every 4 ticks (15 Hz), mid every 8, far every 16; K=4/3/2 candidates per limb; 1 height query per candidate plus one support confirmation; height-field resolution 2 cm near and 5 cm mid/far; the trajectory is resampled across the plan horizon at `max(1 tick, half the plant interval)`. With the planner, the animation-CPU planning reference is 16-17 us/character and about 1.6-1.7 ms for 100 characters. These are planning numbers, not gates or measurements.

## End-to-end crowd budget

The 1.5 ms PCMF budget is **animation CPU only**. It is not a total frame or crowd budget. The end-to-end budget includes:

| Item | 100 characters |
|---|---|
| Kernel step (0.07-0.15 ms/character) | 7-15 ms |
| Kernel contact probes/collision (inside the step) | included above; aggregate separately |
| Coupling/prediction/correction | budget 0.2-0.5 ms |
| PCMF animation (field/solve/FK/report) | <=1.5 ms |
| Pose apply/joint matrices (if CPU) | budget 0.2-0.5 ms |
| Total before render/GPU skinning | 8.9-17.5 ms |

At 60 Hz the frame is 16.7 ms. The crowd target fits only with the kernel at the low end or with a kernel LOD/spatial partition. A 1.5 ms total claim is not made.

### Quality tiers and kernel LOD

| Tier | Characters | Kernel | PCMF |
|---|---:|---|---|
| Near | 8 | 60 Hz full contacts/probes | 60 Hz full field/solve |
| Mid | 32 | 60 Hz reduced probe set, contact LOD | 30 Hz pose, 5-10 Hz field update |
| Far | 60 | 60 Hz single support contact, no swing probes | 15-30 Hz pose, shared/held field, no foot rays |

The kernel tick stays 60 Hz; only contact/probe detail and pose rate are tiered. At least one support contact per character is preserved. Contact priority/eviction is explicit; overflow never silently drops support. A spatial partition or job system is required for the 100-character budget; the table is a design allocation, not a measurement.

### Contact capacity

| Item | Target |
|---|---|
| Contacts per character | 8 limbs x up to 4 sole points |
| Snapshot | per character, fixed capacity |
| 100 characters | 100 per-character snapshots, not one 512-contact world pool |
| Overflow | reject segment/plan; keep support; quality flag |
| Memory | per-character snapshot plus PCMF state; budget in the crowd test |

## Measurement protocol

- Declare the host (CPU, compiler, build type, thread count, affinity), scene, input script, field/data set, LOD, skeleton/joint count, sole probes, and quality configuration.
- Report p50/p95/p99/worst, not a single average. Run at least 10,000 ticks; separate startup and warm-up.
- Include pose apply/joint-matrix generation in the animation cost; if moved to a worker or GPU, measure that time and include it.
- Animate all 100 characters in the measurement. If temporal amortization or off-screen culling is used, report the effective update rate and count.
- Report unique selected poses/clips, pose-hash changes, and transition counts to detect a frozen/shared pose.
- Compare against the reference backend at equal quality, not against a disabled-feature configuration.
- Use an enforcing CTest on a named reference host; on shared runners, compare ratios to a checked-in baseline.

## Kernel reference measurements

One reference host, 60 Hz, single character. These are order-of-magnitude ranges, not CI thresholds.

| Path | Kernel step |
|---|---|
| Flat scene | 6.9-7.6 us |
| Course scene | 31-38 us |

The kernel cost is within the 0.07-0.15 ms common-humanoid budget. The measurement includes probes and collision primitives; the course scene has more triangles/boxes than the flat scene. Re-measure on the target host.

## Memory

| Item | Content |
|---|---|
| PCMF field | shared primitives, pose basis, control anchors, style, coverage metadata; <=2 MB target |
| Per-character state | pose/history, phase, anchors, force-response state, LOD; <=64 KB target |
| Kernel snapshot | `CblCollisionSnapshot`: 37,928 B per character in crowd mode; 64-actor default is not a crowd budget |
| Contact capacity | 8 limbs x up to 4 sole points per character |
| Replay frame | 24 B plus PCMF state |

## Comparison with learned motion

No learned-motion baseline is measured in this repository. The kernel has no training step, network weights, GPU inference, or per-character learned policy; its cost is fixed per tick and scales with contacts/geometry. A learned animation system may produce higher pose fidelity; that is a different cost and a different claim. Use like-for-like movement generation when comparing.

## Tools

| Tool | Content |
|---|---|
| `Bench` | Step cost, AoS throughput, multi-thread scaling, contact load |
| `PCMFBench` (target) | Field weights, pose decode, contact solve, force response, one-FK tick |
| `PCMFCrowdBench` (target) | 100 characters, shared field, LOD, p50/p95/p99, determinism |
| Demo | `--fixed-dt`, `--trace-timing`, `--trace-contact` |
| [Testing](../Testing/README.md) | A-1 to A-6 measurements |

## Optimization order

1. Reduce contact/probe count and solve iterations.
2. Lower PCMF top-k/pose rate/contact detail by LOD.
3. Compact the field and per-character state; remove per-tick allocation.
4. Share field/assets and stagger jobs; keep the kernel step fixed.
