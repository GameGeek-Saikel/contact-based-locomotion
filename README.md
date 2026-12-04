# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/readme/demo-pure-physics.png" alt="Pure physics: one authored clip driven by the CBL kernel on flat ground" width="100%"/>
</p>

CBL is an engine-agnostic locomotion architecture. A movement designer writes one signed contact row per animation,
part, and contact index: a friction demand, an onset, a forward impulse in newton-seconds, and a signed delivery
curve. A deterministic kernel resolves the load, the friction cone, the power budget, gravity, and collision, then
integrates the delivered impulse into horizontal body displacement. The animation supplies pose; it never writes
body state and never authors a force.

Body speed is the integral of the delivered net impulse, not a target that a controller servos toward.

## What works today

| Surface | State | Scope |
|---|---|---|
| [CBL Parameter Studio](Tools/README.md) | Implemented | Import a UAL clip, analyze contact windows, foot paths, and root motion, author the rows, generate and check the drive bank, and preview the CBL replay against a measured ghost. |
| Demo, Pure physics | Implemented | `--mode physics` plays one authored clip at a time on flat ground. The kernel owns displacement and contacts; the clip supplies the visible pose. |
| Fused and PCMF-only layers | In the tree | `--mode fused` and `--mode animation` still build and run, but they are outside the documented surface of this README. |

## Model

| Question | CBL answer |
|---|---|
| Where does movement come from? | The delivered contact impulse after load, the friction cone, the power budget, gravity, and collision. No target speed. |
| What does the designer author? | Per animation, part, and contact index: friction, onset, impulse, curve, brake, and split. |
| Which row runs? | The forced clip's contact plan. Its detected windows open and release the plants; the coupling commits one directive per tick. |
| Where does the push point? | The row's authored impulse vector in character coordinates, rotated by the body facing. It is not the input direction. |
| How does the body stop? | The transition brake: one medium gravity on a grounded no-input tick, distributed by load and capped at body momentum. |
| What does the animation do? | Pose and the proposed contact plan. It reads the kernel force; it never writes it. |

The full model is in [Drive model](Docs/Architecture/DriveModel.md); the numbers are in
[Drive numbers](Docs/Architecture/DriveNumbers.md).

## Screenshots

| Studio | Pure physics |
|---|---|
| ![Studio overview](Docs/Assets/readme/studio-overview-en.png) | ![Pure physics readouts](Docs/Assets/readme/demo-pure-physics-readout.png) |
| Analyze, author, and preview one clip. | Kernel force, foot load, displacement, speed, slip, contacts, and the committed directive. |

| Contact curves | Debug overlays |
|---|---|
| ![Contact curves](Docs/Assets/readme/studio-curves-en.png) | ![Debug overlays](Docs/Assets/readme/studio-debug-en.png) |
| Foot path and root speed across the clip. | Contact projection decals, foot trails, slip, and authored drive impulse. |

## Build

    git lfs install
    git lfs pull
    Build\cbl.bat -Task all

Build\cbl.bat is the supported Windows entry point. Tasks: configure, build, test, all, gate, format, lint, artifacts,
anim, clean, and run.

Manual CMake, from the repository root:

    cmake --preset dev
    cmake --build --preset dev
    ctest --preset dev

## Run Pure physics

    Build\run-demo.bat -Mode physics

The layer starts on flat ground with Walk_Fwd_Loop. The physics panel selects one of the authored clips; every
selection restarts that clip at its first frame. A loop enters at the body-ground speed measured from its contact
windows; a one-shot starts at rest. The panel reports kernel force, foot load, displacement, speed, slip, and the
committed directive. F1 toggles the HUD, R resets, and Ctrl+Q quits.

## Studio

    cd Tools
    npm install
    npm run dev

The Studio analyzes a UAL clip, authors the contact rows, generates and checks the drive bank, and previews the CBL
replay. See [Studio](Tools/README.md).

## Verification

- Build\cbl.bat -Task build builds the kernel, the coupling, the tests, and the demo.
- CTest registers 80 entries; three fused-layer probes are known failures and one probe is skipped. The pure-physics
  probes pass. See [Known failures](Docs/Testing/KnownFailures.md).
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
