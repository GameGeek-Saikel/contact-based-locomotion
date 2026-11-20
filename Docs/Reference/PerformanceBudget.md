# Performance budget

Performance metrics, target budgets, and reference measurements for the kernel and the PCMF.

The kernel is the project's implemented performance claim. The PCMF is the target animation architecture; its 100-character budget is a design gate, not a measured result. The reference Motion Matching backend is a comparison baseline and is not part of the target cost model.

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

The target is 1.5 ms of **animation CPU** for 100 high-precision characters at 60 Hz, or 15 us/character/tick. It excludes the kernel, rendering, and GPU skinning; the LOD and quality level must be declared.

| Stage | Budget per character per tick |
|---|---:|
| Query/control | 1 us |
| Field weights | 4 us |
| Pose decode + transition | 3 us |
| Contact solve + IK | 4 us |
| FK/report | 2 us |
| Slack | 1 us |
| **Total** | **15 us** |

| Aggregate | Target |
|---|---|
| 100 characters, animation CPU p95 | <=1.5 ms |
| 100 characters, p99 / worst | <=2.0 ms / <=2.5 ms |
| Field memory | one shared copy <=2 MB |
| Per-character state | <=64 KB after compaction |
| FK passes/tick | 1 |
| Per-tick heap allocation | 0 |
| Field search | none; O(K) weights, O(Jd) decode |
| Data gate | <=20 cycles / 300 key poses / 2 MB; 95% coverage |

LOD may lower field top-k, pose rate, or swing/contact detail for distant characters. The kernel stays at 60 Hz for all characters. Jobs are deterministic and staggered so 100 characters never perform the same expensive update in one tick.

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
| Kernel snapshot | `CblCollisionSnapshot`: 37,928 B |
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
