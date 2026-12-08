# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/readme/architecture-cbl.svg" alt="CBL architecture: author, runtime, verify" width="100%"/>
</p>

CBL is a contact-impulse locomotion architecture. A designer writes one signed contact row per
animation, limb, and contact index: a friction demand, an onset, a forward impulse in
newton-seconds, and a signed delivery curve. A deterministic kernel resolves the active rows
into per-limb plants, delivers the signed impulse, brakes the body at one gravity when the
movement input retires, applies one friction cone, and integrates horizontal displacement.
Body speed is the integral of the delivered net impulse, not a target that a controller servos
toward.

## What works

| Surface | State | Scope |
|---|---|---|
| Demo, Pure physics | Supported | `--mode physics` plays one UAL clip on flat, slope, and stair terrain, including axis-aligned, diagonal, and lateral stair stances. The kernel owns displacement; the host probes the soles, anchors the stance feet, and solves the legs. |
| Parameter Studio | Supported | Import a UAL clip, analyze contacts and motion, author the rows, bake and check the bank, preview the CBL replay. |
| Demo, fused / animation | Experimental | They build and start, share the same binary, and are not part of the acceptance suite. |
| Kernel and coupling | Supported | Fixed-point drive, contact budget, cone, transition brake, energy ledger, replay hash. |

## Screenshots

<table width="100%">
  <tr>
    <td width="33%" align="center"><img src="Docs/Assets/readme/demo-pure-physics-flat-1280.png" alt="Pure physics on flat ground with the debug UI" width="100%"/></td>
    <td width="33%" align="center"><img src="Docs/Assets/readme/demo-pure-physics-slope-1280.png" alt="Pure physics on a slope with the debug UI" width="100%"/></td>
    <td width="33%" align="center"><img src="Docs/Assets/readme/demo-pure-physics-stairs-1280.png" alt="Pure physics on stairs with the debug UI" width="100%"/></td>
  </tr>
  <tr>
    <td align="center">Flat ground, with the left readout and right tuning panel.</td>
    <td align="center">Slope, with the same debug UI.</td>
    <td align="center">Stairs, with the same debug UI.</td>
  </tr>
</table>

<table width="100%">
  <tr>
    <td width="33%" align="center"><img src="Docs/Assets/readme/studio-overview-en-1280.png" alt="Studio overview" width="100%"/></td>
    <td width="33%" align="center"><img src="Docs/Assets/readme/studio-curves-en-1280.png" alt="Studio contact curves" width="100%"/></td>
    <td width="33%" align="center"><img src="Docs/Assets/readme/studio-debug-en-1280.png" alt="Studio debug overlays" width="100%"/></td>
  </tr>
  <tr>
    <td align="center">Analysis, parameters, and timeline.</td>
    <td align="center">Foot path and speed across the clip.</td>
    <td align="center">Contact decals, foot trails, slip, and drive impulse.</td>
  </tr>
</table>

## Build

```bat
git lfs install
git lfs pull
Build\cbl.bat -Task all
```

`Build\cbl.bat` is the supported Windows entry point. Tasks: `configure`, `build`, `test`,
`all`, `gate`, `format`, `lint`, `artifacts`, `anim`, `clean`, `run`. Pass `-Mirror <url>`
(or set `CBL_GIT_MIRROR`) when GitHub is reachable only through a dependency mirror.

Manual CMake:

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

## Run

```bat
Build\run-demo.bat -Mode physics
Build\run-demo.bat -Mode physics -Terrain slope
Build\run-demo.bat -Mode physics -Headless -Primitive 9
```

`--mode physics` is the default. The panel selects a clip, terrain, and ground medium. Each
selection restarts the clip at its first frame. A loop enters at the body-ground speed measured
from its contact windows; a one-shot starts at rest.

| Input | Action |
|---|---|
| T | Next terrain |
| R | Reset |
| F1 | Toggle HUD |
| Ctrl+Q | Quit |

## Studio

```bash
cd Tools
npm ci
npm run dev
```

The studio analyzes a clip, authors the rows, generates and checks the bank, and previews the
CBL replay against a measured ghost. See [Studio](Tools/README.md).

## Performance

<p align="center">
  <img src="Docs/Assets/readme/performance-cbl.svg" alt="Measured per-tick performance against a 16.7 ms frame" width="100%"/>
</p>

| Workload | Result | Share of 16.7 ms frame |
|---|---|---|
| Frame budget, 60 Hz | 16.7 ms | 100% |
| Drive step, prevalidated bank | 2.014 µs | 0.012% |
| Contact load, per actor | 9.456 µs per actor tick | 0.057% |
| Contact load, 64 actors combined | 0.605 ms per tick | 3.6% |
| Host move | 6 µs, 0 B allocated | 0.036% |
| Contact budget | 0.150 ms per actor tick | 0.90% |
| Physics startup, one clip | 384 ms | one-time |
| CTest | 38 passed | — |
| Studio unit tests | 419 passed, 1 skipped | — |

Measured on the development host (Windows, MSVC 19.51, RelWithDebInfo). Re-measure on the
target CPU. These figures cover kernel and host compute; rendering and skinning are outside
this budget. The contact budget is 0.150 ms per actor tick; the measured load is 6.3% of it.
Per-actor steady-state work is about 0.1% of a 60 Hz frame. The combined 64-actor contact
load is 0.605 ms per tick, 3.6% of the frame.

## Verification

- `Build\cbl.bat -Task all` configures, builds, and runs 38 CTest entries.
- The pure-physics probes cover flat, slope, stairs, jog, strafe, one-shot, and clip switch.
- The Studio passes `npm run typecheck`, `npm test`, `npm run build`, and `npm run check:isolation`.

## Repository

| Path | Content |
|---|---|
| `Cbl` | Kernel, coupling contract, PCMF |
| `Demo` | Pure-physics showcase, assets, renderer |
| `Tools` | CBL Parameter Studio |
| `Test` | Kernel, drive, contact, host, and acceptance tests |
| `Benchmarks` | Kernel, contact, host, and drive microbenchmarks |
| `Docs` | Architecture, references, and the paper |
| `Build` | CMake modules, batch entry points, generated output |

## Documentation

Start with [Documentation](Docs/README.md). The [paper](Docs/Paper/README.md) is available in
English and Chinese; the PDFs are checked in.

## License

MIT. See [LICENSE](LICENSE). Borrowed assets keep their own licenses.