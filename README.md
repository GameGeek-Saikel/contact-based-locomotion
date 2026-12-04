# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/showcase-fused.png" alt="CBL reference demo" width="100%"/>
</p>

CBL is an engine-agnostic locomotion architecture. A movement designer authors one signed contact row per animation,
contact part, and contact index: an onset, a forward impulse in newton-seconds, a signed curve over the delivery
window, and, for a brake row, a reverse share and split. A deterministic kernel resolves the active rows, the
contact load, the friction cone, the positive power budget, the transition brake, and collision into horizontal body
displacement. A physics-coupled motion field generates pose whose phase follows the achieved speed.

The kernel is the only body writer. The animation never writes body state and never authors a force. The designer
authors the contact; the body speed is the integral of the delivered net impulse, not a target the controller servos
toward.

## Model

| Question | CBL answer |
|---|---|
| Where does body movement come from? | The signed contact impulse of the active rows, after load, the cone, the power budget, gravity, and collision. No target speed. |
| How does a designer build a technique? | Per animation, part, and contact index: friction, onset, impulse, curve, brake, and split. |
| Which row runs? | The PCMF selects the active animations and Q16 weights; the contact plan supplies the contact index and release tick; the coupling commits one DriveDirective. |
| Where does the push point? | The row's authored impulse vector in character coordinates, rotated by the body facing. It is not the input direction. |
| How does the body stop? | The transition brake: one medium gravity on a grounded no-input or intent-direction-change tick, distributed by load, capped at the body momentum, and served before the drive. |
| What about height, facing, collision? | Accounted channels with one writer and one budget each. Height is a support plan with lift work; facing is an angular ledger; collision slide is accounted. |
| What about the animation? | Pose, phase, the contact plan, anchors, and the proposed directive. It reads the kernel force; it never writes it. |

The model is in [Drive model](Docs/Architecture/DriveModel.md); the authoring surface is
[Locomotion profile](Docs/Reference/LocomotionProfile.md); the numbers are in
[Drive numbers](Docs/Architecture/DriveNumbers.md).

## Architecture

| Layer | Responsibility | Code |
|---|---|---|
| Kernel | Canonical state, directive resolution, contact budget and load, friction cone, drive, transition brake, power, collision, accounted height and facing, energy ledger | Cbl/Core, Cbl/Math |
| Coupling | Contract, directive slot, prediction, correction, plan and motion ledgers | Cbl/Coupling |
| Animation | Field, phase, pattern, contact plan, pose, force feedback, proposed directive | Cbl/Animation/Pcmf |

The kernel does not link the animation backend. A host may replace the animation behind the contract without changing
the kernel; see [Host integration](Docs/Reference/HostIntegration.md).

## Data

| Document | Owner | Content |
|---|---|---|
| LocomotionProfile.toml | Movement designer | One signed contact row per animation, part, and contact index: friction, onset, impulse, curve, brake, and split. |
| ProjectConfig.toml | Technical artist / technical director | Character, world, analysis settings, and the animation/part/contact binding. |

The bake turns the two documents into one fixed-capacity DriveBank. The kernel never parses a file and never sees a
name; see [Drive bank](Docs/Reference/LdfSchema.md). Stride, cadence, stance window, and clip entry speed are runtime
measures, not authoring fields.

## The tick

    input -> intent -> directive -> contact -> resolve rows -> plants -> transition brake
          -> drive share -> cone -> gravity -> power -> forced -> integrate -> slide -> facing -> write
          -> query -> predict -> animation -> report -> correct -> commit -> snapshot

The directive for tick N is committed at the end of N-1. The animation at N proposes N+1. The kernel never reads a
predicted contact or a drafted directive. See [Frame pipeline](Docs/Architecture/FramePipeline.md).

## Build

    git lfs install
    git lfs pull
    Build\cbl.bat -Task all

Build\cbl.bat is the supported Windows entry point. Tasks: configure, build, test, all, gate, format, lint, artifacts,
anim, clean, and run. The scripts under Build are plain batch files.

Manual CMake, from the repository root:

    cmake --preset dev
    cmake --build --preset dev
    ctest --preset dev

## Run the demo

    Build\run-demo.bat                          rem menu
    Build\run-demo.bat -Mode fused              rem kernel body plus PCMF
    Build\run-demo.bat -Mode physics            rem kernel-only physics, one clip at a time
    Build\run-demo.bat -Mode physics -Terrain slope
    Build\run-demo.bat -Mode animation          rem PCMF motion-field layer
    Build\run-demo.bat -Check                   rem layer smoke, retarget, log and force check, screenshots

The physics layer exposes the 26 Studio demo clips under their full SourceClip names. A loop enters at the body
ground speed measured from the clip contact windows; a one-shot starts at rest. The PCMF field keeps 20 locomotion
states and the showcase also exposes the turns and the three Jog_Fwd_Enter clips. See [Demo](Docs/Implementation/Demo.md).

All layers write demo.log, input.log, and ticks.csv under Build/out/logs; override with --log-dir.

## Studio

Tools is the CBL Parameter Studio: it analyzes a UAL clip, authors the contact rows, generates and checks the bank,
and previews the CBL replay with the measured reference as a ghost. See [Studio](Tools/README.md).

## Integration

| Consumer | Entry point |
|---|---|
| C++ kernel host | #include &lt;Cbl/Cbl.h&gt; |
| Coupling host | #include &lt;Cbl/Coupling/Contract.h&gt; |
| PCMF backend | #include &lt;Cbl/Animation/Pcmf/Pcmf.h&gt; |
| C ABI host | #include &lt;Cbl/Abi/CblAbi.h&gt; |
| Engine host | [Host integration](Docs/Reference/HostIntegration.md) |

## Verification

The build and tests are the evidence. In the current tree:

- CBL builds with Build\cbl.bat -Task build.
- CTest registers 79 entries; three demo probes are known failures and one probe is skipped. See [Known failures](Docs/Testing/KnownFailures.md).
- The Studio passes typecheck, unit tests, the production build, the isolation check, and the CBL preview end-to-end test. See [Testing](Docs/Testing/README.md).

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
body-level transition brake, the corrected energy ledger, and the fixed-point drive path. The current tree is the
reference. Start with [Documentation](Docs/README.md).

## License

MIT. See [LICENSE](LICENSE). Borrowed assets keep their own licenses; see
[Borrowed components](Docs/Reference/BorrowedComponents.md).
