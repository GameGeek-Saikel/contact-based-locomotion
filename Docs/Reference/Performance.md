# Performance

CBL targets a 60 Hz kernel tick and a 16.7 ms frame. The kernel is designed to stay under
0.150 ms per humanoid step on the reference CPU. Animation, rendering, and skinning are outside
that budget.

## Measured results

Results from the development host (Windows, MSVC 19.51, `RelWithDebInfo`, 2026-12):

| Workload | Command | Result |
|---|---|---|
| Drive step, prevalidated bank | `CBLKernelBench --drive-only` | 1.55 µs per step |
| Drive step, per-tick validation | `CBLKernelBench --drive-only` | 1.69 µs per step |
| Contact load, 64 actors | `CBLKernelBench --contact-only` | 7.72 µs per actor tick |
| Contact load, 64 actors combined | same | 0.494 ms per tick |
| Host move | `CBLKernelBench --host-only` | 5.9 µs per move, 0 B allocated |
| CTest entries | `ctest --preset dev` | 38 passed |
| Studio unit suite | `npm test` | 419 passed, 1 skipped |

The contact budget is 0.150 ms per actor tick; the measured 7.72 µs is 5.1% of it. Against a
16.7 ms frame, contact load is 0.046% per actor, host move is 0.035%, and the drive step is
0.009%. The 64-actor contact load is 0.494 ms per tick, 3.0% of the frame. The drive step is not
the dominant demo cost: clip sampling, ground probes, and leg IK run on the host side.

## Rules

- No heap allocation inside the kernel step. The drive and contact paths use fixed-capacity
  arrays and POD blocks.
- No `std::string`, formatting, or file I/O inside a tick.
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
