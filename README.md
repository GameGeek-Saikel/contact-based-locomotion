# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/readme/demo-home-2560.png" alt="Pure physics on a slope, 2560 x 1440" width="100%"/>
</p>

CBL is an engine-agnostic locomotion architecture. A movement designer writes one signed contact row per animation,
part, and contact index: a friction demand, an onset, a forward impulse in newton-seconds, and a signed delivery
curve. A deterministic kernel resolves the load, the friction cone, the support power cap, gravity, and collision, then
integrates the delivered impulse into horizontal body displacement. The animation supplies pose; it never writes
body state and never authors a force.

Body speed is the integral of the delivered net impulse, not a target that a controller servos toward.

## What works today

| Surface | State | Scope |
|---|---|---|
| [CBL Parameter Studio](Tools/README.md) | Implemented | Import a UAL clip, analyze contact windows, foot paths, and root motion, author the rows, generate and check the drive bank, and preview the CBL replay against a measured ghost. |
| Demo, Pure physics | Implemented | `--mode physics` plays one authored clip at a time on flat, slope, and stair ground. The kernel owns displacement and contacts; the host probes the mesh soles, pins stance feet, tilts them to the slope, and supplies the true normal load. Per-limb `max_force`, `force_rise`, and `peak_power` drive the automatic gravity support, so a walkable slope holds the gait without a per-slope row. |
| Demo, Pure animation | Implemented | `--mode animation` runs the same authored clips through the pure-animation layer. Foot planting, toe/heel contact, slope tilt, and the downhill governor now hold slopes and stairs; the slope case is public. |
| Fused layers | In the tree | `--mode fused` still builds and runs, but three fused probes remain known failures and the fused layer is outside the documented surface of this README. |

## Model

| Question | CBL answer |
|---|---|
| Where does movement come from? | The delivered contact impulse after load, the friction cone, the per-limb support power cap, gravity, and collision. No target speed. |
| What does the designer author? | Per animation, part, and contact index: friction, onset, impulse, curve, brake, and split. |
| Which row runs? | The forced clip's contact plan. Its detected windows open and release the plants; the coupling commits one directive per tick. |
| Where does the push point? | The row's authored impulse vector in character coordinates, rotated by the body facing. It is not the input direction. |
| How does the body stop? | The transition brake: one medium gravity on a grounded no-input tick, distributed by load and capped at body momentum. |
| What does the animation do? | Pose and the proposed contact plan. It reads the kernel force; it never writes it. |

The full model is in [Drive model](Docs/Architecture/DriveModel.md); the numbers are in
[Drive numbers](Docs/Architecture/DriveNumbers.md).

## Screenshots

The homepage banner is 2560 x 1440. The four screenshots below use 1280 x 720 files and display at 640 x 360; the two demo images keep the full showcase debug UI.

| Flat ground | Slope |
|---|---|
| <img src="Docs/Assets/readme/demo-pure-physics-flat.png" width="640" height="360" alt="Flat-ground debug UI"> | <img src="Docs/Assets/readme/demo-pure-physics-slope-debug.png" width="640" height="360" alt="Slope debug UI"> |
| HUD, showcase, skeleton, contact probes, kernel force, load, speed, and slip. | The same debug UI on the 18.26° incline, with foot planting and slope tilt. |

| Studio analysis | Studio charts |
|---|---|
| <img src="Docs/Assets/readme/studio-analysis-1280.png" width="640" height="360" alt="Studio analysis with debug overlays"> | <img src="Docs/Assets/readme/studio-curves-1280.png" width="640" height="360" alt="Studio analysis charts"> |
| Per-limb Character groups, contact projection decal, sole slip, drive impulse, body velocity, preview, and timeline. | Foot-height chart with the same four debug layers, Character groups, and timeline. |

## Build

    git lfs install
    git lfs pull
    Build\cbl.bat -Task all

Build\cbl.bat is the supported Windows entry point. Tasks: configure, build, test, all, gate, format, lint, artifacts,
anim, clean, and run.

Build\package-megagrants.ps1 builds the release preset and the Studio, then writes the Win64 demo and Studio upload
archives under Build/out/megagrants.

Manual CMake, from the repository root:

    cmake --preset dev
    cmake --build --preset dev
    ctest --preset dev

## Performance requirements

CBL runs on a fixed 60 Hz kernel tick. The target frame budget is 16.7 ms, and the kernel is designed to leave
animation, rendering, and GPU skinning outside that budget.

| Item | Requirement |
|---|---|
| Kernel step | 0.07-0.15 ms per humanoid, 0.15-0.35 ms for the complex path, 0.12-0.25 ms for a large creature, per character per tick |
| Reference measurement | 6.9-7.6 us per flat-scene step and 31-38 us per course step on the recorded host |
| Allocations | No heap allocation inside the kernel step |
| Per-character state | 64 KB or less after compaction |
| Shared PCMF field | 2 MB or less |
| Contact benchmark | P0 is 0.15 ms per actor per tick; a hard failure requires `--enforce-contact-gate` and 3 times P0 |

The numbers are measured or planning references, not CI gates. Re-measure on the target CPU, compiler, build type, and
scene. The full protocol is in [Performance budget](Docs/Reference/PerformanceBudget.md).

## Run Pure physics

    Build\run-demo.bat -Mode physics

CBLDemo.exe starts this layer when `--mode` is omitted. The layer starts on flat ground with Walk_Fwd_Loop. The
physics panel selects one of the authored clips; every
selection restarts that clip at its first frame. A loop enters at the body-ground speed measured from its contact
windows; a one-shot starts at rest. The panel reports kernel force, foot load, displacement, speed, slip, and the
committed directive. F1 toggles the HUD, R resets, and Ctrl+Q quits.

## Studio

    cd Tools
    npm install
    npm run dev

The Studio analyzes a UAL clip, authors the contact rows, generates and checks the drive bank, and previews the CBL
replay. Its release package bundles the CC0 demo assets; the loopback launcher loads them directly, and a
double-clicked file asks for the extracted folder once. See [Studio](Tools/README.md).

## Verification

- Build\cbl.bat -Task build builds the kernel, the coupling, the tests, and the demo.
- CTest registers 80 entries; three fused-layer probes are known failures and one probe is skipped. The pure-physics
  and pure-animation probes pass; CBLPcmlTests has 45 passing cases. See [Known failures](Docs/Testing/KnownFailures.md).
- The Studio passes typecheck, unit tests, the production build, the isolation check, and the CBL preview end-to-end
  test. See [Testing](Docs/Testing/README.md).

## Repository layout

| Path | Content |
|---|---|
| Cbl | Kernel, coupling contract, and PCMF |
| Demo | Reference demo, animation runtime, and assets |
| Tools | CBL Parameter Studio |
| Test | Unit, conformance, and acceptance tests |
| Benchmarks | Kernel and host benchmarks |
| Docs | [Documentation](Docs/README.md) and the paper |
| Build | CMake modules, batch entry points, generated output |

## Documentation

The pages describe the current architecture only: the per-animation drive rows, the directive, the signed curve, the
body-level transition brake, and the fixed-point drive path. The current tree is the reference. Start with
[Documentation](Docs/README.md).

## License

MIT. See [LICENSE](LICENSE). Borrowed assets keep their own licenses; see
[Borrowed components](Docs/Reference/BorrowedComponents.md).
