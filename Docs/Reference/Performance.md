# Performance

CBL targets a 60 Hz kernel tick and a 16.7 ms frame. The kernel is designed to stay under
0.15 ms per humanoid step on the reference CPU; animation, rendering, and skinning are outside
that budget.

## Measured results

Results from the development host (Windows, MSVC 19.51, `RelWithDebInfo`, 2026-12):

| Workload | Command | Result |
|---|---|---|
| Drive step, prevalidated bank | `CBLKernelBench --drive-only` | 2.014 µs per step |
| Drive step, per-tick validation | `CBLKernelBench --drive-only` | 2.283 µs per step (1.134x slower) |
| Contact load, 64 actors | `CBLKernelBench --contact-only` | 9.456 µs per actor tick |
| Contact load, 64 actors combined | same | 0.605 ms per tick |
| Contact load, AoS 64 | `CBLKernelBench --contact-only` | 8.623 µs per actor tick |
| Host move | `CBLKernelBench --host-only` | 6 µs per move, 0 B allocated |
| Physics startup, one clip | `CBLDemo --mode physics --frames 1` | 384 ms |
| Physics startup, all 26 clips | same with `--dump-clip-analysis` | 496 ms |

The contact budget is 0.150 ms per actor tick; the measured 0.00946 ms is 6.3% of it. Against
a 16.7 ms frame, contact load is 0.057% per actor, host move is 0.036%, and the drive step is
0.012%; single-actor steady-state total is about 0.1%. The 64-actor contact load is 0.605 ms per tick, 3.6%
of the frame. The drive step is not the dominant cost of the demo: clip sampling, ground probes,
and leg IK run on the host side.

## What changed

| Change | Effect |
|---|---|
| Bank validation is cached | The step no longer scans and duplicate-checks 256 rows every tick; 13.4% faster drive step |
| Clip analysis is lazy | Startup analyzes the selected clip, not all 26; about 23% faster startup |
| Strict aliasing is enabled | The old C ABI type-punning exemption was removed with the ABI |
| Bank header check only | A prevalidated bank checks magic and format, then trusts the load |
| Lazy primitive info | The host re-measures one clip and updates the loop's primitive entry |

## Rules

- No heap allocation inside the kernel step. The drive and contact paths use fixed-capacity
  arrays and POD blocks.
- No `std::string`, no formatting, and no file I/O inside a tick.
- Validate data at the boundary, then pass a prevalidated flag; do not repeat the scan.
- Keep the display rate a multiple of the tick rate. The demo caps at 120 fps by default.
- Measure on the target CPU before changing a budget. CI machines are noisy; benchmarks print
  values and do not fail on time by default.

## Reproduce

```bash
cmake --preset dev
cmake --build --preset dev
Build/out/dev/Benchmarks/CBLKernelBench.exe --drive-only
Build/out/dev/Benchmarks/CBLKernelBench.exe --contact-only
Build/out/dev/Benchmarks/CBLKernelBench.exe --host-only
```

`--enforce-contact-gate` turns the contact result into a hard gate at three times the P0
budget. It is off by default so a shared runner does not report machine noise as a regression.
