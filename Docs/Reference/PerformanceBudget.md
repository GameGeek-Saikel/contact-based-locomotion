# Performance budget

The cost model: what is measured per tick, what the kernel budget is, and what is a planning reference rather than a
gate. The kernel has no per-character policy, network, or training data; its cost is fixed per tick and scales with the
active rows, contacts, and geometry.

## 1. Metrics

| Metric | Content |
|---|---|
| A-1 | CPU time per locomotion step |
| A-2 | Collision query and sweep counts |
| A-3 | Per-tick allocations and state writes |
| A-4 | Contact probe count and force-aggregation time |
| A-5 | PCMF field and solve cost, FK passes, p50/p95/p99 |
| A-6 | 100-character crowd throughput with a shared field and LOD |

A-1, A-2, and A-4 are printed by the benchmarks. A-3 is a code rule: no heap allocation in the kernel step. A-5 and A-6
are planning references; no target fixes them.

## 2. Kernel budget

| Path | Per character, per tick |
|---|---|
| Humanoid, common | 0.07-0.15 ms |
| Complex path (slide, climb, multi-leg) | 0.15-0.35 ms |
| Large creature (contact QP) | 0.12-0.25 ms |

Kernel cost includes contact and probe work and integration. It excludes animation, rendering, and GPU skinning. The
contact-load benchmark states its own P0 as 0.15 ms per actor per tick.

## 3. What the drive adds

| Work | Cost |
|---|---|
| Directive validation | O(`MaxActiveAnims`) per tick |
| Row lookup | O(log `MaxDriveRows`) per active animation and limb |
| Resolved row blend | O(`MaxActiveAnims`) per limb |
| Curve sampling | O(`MaxCurveIntervals`) per plant at enable; O(1) interpolation per tick |
| Plant advance | O(`MaxDriveLimbs`) per tick |
| Energy ledger | O(1) per channel |

The bank is read-only and shared. The per-tick drive cost does not grow with the number of authored animations, only
with the active set and the limbs.

## 4. Memory

| Item | Content |
|---|---|
| Drive bank | Rows, media, externals, policy; one shared copy |
| Per-character state | Canonical 48 B, working state, plant set, facing, ledgers; target 64 KB or less with the animation state |
| Contact snapshot | `CblCollisionSnapshot`: 37,928 B per character in crowd mode |
| Replay frame | 24 B plus the drive directive and the plant records |
| PCMF field | Shared primitives, pose basis, anchors, coverage; 2 MB target |

## 5. What is measured

| Target | Prints | Fails |
|---|---|---|
| `CBLKernelBench` | Step cost, AoS throughput, equivalent bandwidth, thread scaling | Never; a local measurement |
| `CBLKernelBenchContact` | A-1, A-2, and A-4 contact load against P0 | Only with `--enforce-contact-gate` and a measured cost above 3 times P0 |
| `CBLKernelBenchHost` | A-1, A-2, and A-4 through the host backend | Never |
| `CBLAnimationBench` | Database build, search, and tick cost of the borrowed animation runtime | Never |

A-5 has no target yet: the animation benchmark measures the borrowed Motion Matching runtime, a comparison baseline,
not the PCMF.

Recorded on one reference host, 60 Hz and one character: a flat scene takes 6.9-7.6 us per step and a course scene
31-38 us. The range includes probes and collision primitives. Re-measure on the target host; these are not CI thresholds.

## 6. Planning references

| Figure | Value | Role |
|---|---|---|
| PCMF field and solve, 100 characters at 60 Hz | 1.5 ms animation CPU, 15 us per character per tick | Planning reference |
| Planner | 1-2 us per character per tick, 16-17 us with the field and solve | Planning reference |
| Crowd tiers | Near 8, mid 32, far 60 characters at a 60 Hz kernel tick | Design allocation |
| Field memory | One shared copy, 2 MB or less | Target |
| Per-character state | 64 KB or less after compaction | Target |

The 1.5 ms is animation CPU only. It excludes the kernel, rendering, pose apply, and GPU skinning. LOD may lower field
top-k, pose rate, or swing and contact detail; the kernel tick stays at 60 Hz and at least one support contact per
character is kept.

## 7. The gate rule

- No crowd or frame-time claim is a gate. No test fails on a crowd count or a frame time, and no document presents one
  as measured.
- A budget number is labeled measured or planning. The two do not mix inside one table.
- The kernel budget is the only per-tick number with a measured basis; even it is re-measured on the target host rather
  than enforced in CI.
- Degradation changes pose and contact quality, never kernel authority or displacement.

## 8. Measurement protocol

- Declare the host (CPU, compiler, build type, threads, affinity), scene, input script, bank and data set, LOD,
  skeleton, sole probes, and quality configuration.
- Report p50, p95, p99, and worst over at least 10,000 ticks; separate startup and warm-up.
- Include pose apply and joint matrices in animation cost, and report worker or GPU time where those stages moved.
- Animate every character in a crowd measurement; when culling or amortization is used, report the effective rate and
  count.
- Compare at equal quality, not against a disabled-feature configuration.

## 9. What is not claimed

No total frame time, no 100-character gate, no GPU or skinning claim, and no learned-motion baseline. The kernel has no
network, weights, training data, or per-character policy.

## Related documents

- [Kernel architecture](KernelArchitecture.md): modules and the tick.
- [Drive model](../Architecture/DriveModel.md): the row resolution and plant cost.
- [Numeric model](NumericModel.md): quanta and the ledger.
- [Testing](../Testing/README.md): the gates.
