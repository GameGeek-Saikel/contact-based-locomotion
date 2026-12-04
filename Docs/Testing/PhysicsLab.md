# Physics lab


The headless physics CLI is a fixed-tick kernel session with a chained state hash, and the deterministic entry
point for the kernel and host adapters without an animation layer.

## 1. What it is

`CBLPhysicsLabCore` links `CBL::Kernel`, `CBL::HostGeometry`, and `CBL::HostBackend`. CMake rejects a link closure
that reaches `CBL::Animation`, `CBL::MotionCoupling`, or `CBLDemo`. One binary hosts both the visual session and the
headless CLI; there is no separate executable.

## 2. Run

`-Task run` passes `-Mode` to `--mode` and accepts only `fused`, `physics`, and `animation`. This lab is internal, so
start the built binary:

```cmd
Build\out\dev\Demo\CBLDemo.exe --mode internal-capsule --scenario walk
Build\out\dev\Demo\CBLDemo.exe --mode internal-capsule --headless --scenario walk --frames 600 --hash-every 60
```

`--mode physics` is a different path that runs the kernel with one PCMF primitive.

## 3. Options

| Option | Headless | Visual | Default |
|---|---|---|---|
| `--scenario` | yes | yes | `walk` |
| `--world` | yes | yes | `flat`, or the world the slope and stairs scenarios select |
| `--frames` | yes | yes | 600 ticks headless; no limit visual |
| `--hash-every N` | yes | no | 60 |
| `--trace-physics` | yes | no | off |
| `--hidden` | no | yes | off |
| `--screenshot PATH` | no | yes | none |

A screenshot needs a frame limit. `--help` lists the headless options.

## 4. Scenarios and worlds

| Scenario | Input script |
|---|---|
| `idle` | No input |
| `walk` | Forward, with sprint after tick 180 |
| `strafe_left` / `strafe_right` | Lateral input on one axis |
| `turn` | Forward for 60 ticks, then lateral input |
| `stop` | Forward for 60 ticks, then release |
| `slope` / `stairs` | Forward for every tick |

| World | Geometry |
|---|---|
| `flat` | One box whose top face is `z = 0`, 200 m square |
| `slope` | A triangle mesh rising 8.5 m over 8 m |
| `stairs` | Six 0.18 m risers with 0.5 m depth |

The session starts at `z = 0.92 m` with a mass of 80 kg and steps at 1/60 s.

## 5. Output and state hash

```text
PHYS start scenario=walk world=flat frames=600
PHYS tick=<n> hash=<16 hex digits> pos=(<x>,<y>,<z>) speed=<m/s> grounded=<0|1> contacts=<n> sweeps=<n>
PHYS done hash=<16 hex digits> pos=(<x>,<y>,<z>) speed=<m/s>
```

The CLI prints a `PHYS tick=` line every `--hash-every` ticks, on the last tick, and on every tick with
`--trace-physics`. The hash chains the kernel state hash each tick, so two runs of the same command print the same
sequence. A non-finite position or speed exits with code 3.

## 6. Acceptance role

`CBLPhysicsLabTests` (label `physics`) is the automated entry point. It drives the same session class as the CLI and
covers four cases:

- `PhysicsLab.FlatWalkIsFiniteAndGrounded`: walking stays finite, grounded, above 0.5 m, with a positive speed.
- `PhysicsLab.ResetAndReplayAreBitIdentical`: two sessions reach the same hash and position, and reset returns both to the same hash.
- `PhysicsLab.SlopeMeshIsQueryable`: the slope mesh returns a contact with an upward normal.
- `PhysicsLab.StrafeMovesLateralAndStairsSupport`: strafing moves laterally, and the stairs world supports the body above 0.92 m.

The CLI is the manual evidence path: run one command twice and compare the `hash` column. The test asserts the same
determinism, and the hash sequence is the evidence a run leaves behind. A green run covers the kernel session and
host adapters only. It is not evidence for the drive channel or for an animation layer.

## 7. Limits

- The session adds one body capsule to the host character's contact probes. There is no animation skeleton, foot lock, or display grounding.
- The slope world has a mesh query test, not a slope-walk gate.
- The lab has no network transport. Determinism is a local fixed-tick claim.
- Visual mode draws reference geometry wireframes for inspection, not measurement.

## 8. Related documents

- [Testing](README.md): targets, commands, and the drive gates.
- [Kernel](../Architecture/Kernel.md): the solve this session drives.
- [Status](../Architecture/Status.md): the canonical matrix.
