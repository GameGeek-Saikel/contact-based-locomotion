# Capsule physics lab

## Purpose

The capsule lab is the **reference** physics subset of the Demo: the kernel and
host adapters without the UAL/PCMF animation layer. It is not the pure-physics
showcase; that layer is `CBLDemo --mode physics` and is documented in
[Demo](../Implementation/Demo.md). Both capsule modes run inside `CBLDemo` and
share `CBLPhysicsLabCore`:

- Visual mode (`CBLDemo --mode internal-capsule`): opens a window and draws the capsule, probes, support points, and reference world.
- Headless mode (`CBLDemo --mode internal-capsule --headless`): fixed-tick CLI for deterministic tests and replay.

The core links only:

- `CBL::Kernel`
- `CBL::HostGeometry`
- `CBL::HostBackend`

It does not link `CBL::Animation`, `CBL::MotionCoupling`, or `CBLDemo`. The visual path uses `CBLDemoKit` for SDL3, OpenGL, and ImGui. Headless runs do not create a window.

## Build

Both modes are built with the Demo binary. Relevant CMake options and defaults:

| Option | Default | Effect |
|---|---|---|
| `CBL_BUILD_PHYSICS_LAB` | `ON` | Builds `CBLPhysicsLabCore` and `CBLPhysicsLabTests`. |
| `CBL_BUILD_DEMO` | `ON` | Builds `CBLDemo`, which hosts the visual and headless paths. |
| `CBL_BUILD_KERNEL` | `ON` | Required by the core. |
| `CBL_BUILD_TESTS` | `ON` | Registers `CBLPhysicsLabTests` when the core is built. |

There is no separate Physics Lab executable.

Build the Demo through the repository entry point:

```cmd
Build\cbl.bat -Task build
```

## Run

Open the visual lab:

```cmd
Build\cbl.bat -Task run -Mode capsule
```

Select a scenario or world:

```cmd
Build\cbl.bat -Task run -Mode capsule --scenario walk
Build\cbl.bat -Task run -Mode capsule --scenario stairs
Build\cbl.bat -Task run -Mode capsule --scenario slope --world slope
```

Run headless:

```cmd
Build\cbl.bat -Task run -Mode capsule --headless --scenario walk --frames 600 --hash-every 60
```

## Visual controls

| Input | Action |
|---|---|
| W / A / S / D | Move forward, left, back, or right. Overrides the automatic scenario script. |
| Shift | Sprint. |
| Space | Pause or resume. |
| `.` | Single step. |
| R | Reset. |
| 1..8 | Switch scenario. |
| F1 | Show or hide the HUD. |
| F2 | Show or hide probes. |
| Mouse drag | Orbit the camera. |
| Wheel | Zoom. |
| Esc | Exit. |

The HUD shows the current scenario and world, tick and pause state, position, speed, grounded state, contact count, shape sweep count, world box and triangle counts, `StateHash`, and the input hints.

## Visual options

| Option | Effect |
|---|---|
| `--scenario` (`idle`, `walk`, `strafe_left`, `strafe_right`, `turn`, `stop`, `slope`, `stairs`) | Select the input script. |
| `--world` (`flat`, `slope`, `stairs`) | Override the world. `slope` and `stairs` scenarios select their world when `--world` is omitted. |
| `--frames N` | Render N frames, then exit. Use for screenshots and smoke runs. |
| `--hidden` | Create a hidden window for offscreen capture. |
| `--screenshot FILE` | Write the last frame as a PNG. Requires `--frames`. |

## Headless options

| Option | Effect |
|---|---|
| `--scenario ...` | Select the fixed input script. |
| `--world ...` | Override the world. |
| `--frames N` | Number of physics ticks. Default is 600. |
| `--hash-every N` | Print `StateHash` every N ticks. Default is 60. |
| `--trace-physics` | Print one line per tick. |
| `--help` | Print usage. |

Headless output starts with `PHYS start`, prints `PHYS tick=` lines with tick, hash, kernel position, horizontal speed, grounded state, contact count, and shape sweep count, and ends with `PHYS done`. A non-finite state exits with a failure.

Run the same command twice. The `StateHash` sequence must be identical.

## Tests

`CBLPhysicsLabTests` is a GoogleTest target labeled `physics`. It covers:

- `PhysicsLab.FlatWalkIsFiniteAndGrounded`: flat walking stays finite, grounded, at a positive height, and moves forward.
- `PhysicsLab.ResetAndReplayAreBitIdentical`: two identical sessions produce the same hash and position; reset returns both to the same hash.
- `PhysicsLab.SlopeMeshIsQueryable`: the slope mesh returns contacts with an upward normal.
- `PhysicsLab.StrafeMovesLateralAndStairsSupport`: strafing moves laterally, and the stairs world supports the character above 0.92 m.

Run the full suite through the repository entry point:

```cmd
Build\cbl.bat -Task test
```

Visual smoke test:

```cmd
Build\cbl.bat -Task run -Mode capsule --scenario walk --frames 30 --hidden --screenshot Build/out/dev/physics-lab.png
```

## Constraints

CMake checks these link closures at configure time:

- `CBLPhysicsLabCore` must not reach `CBL::Animation`, `CBL::MotionCoupling`, or `CBLDemo`.
- `CBLPhysicsLabTests` links only the core and GoogleTest.

## Current limits

- The character is a pure physics capsule with static foot probes. It does not follow an animation skeleton; the animated showcase layers are `--mode fused`, `--mode physics`, and `--mode animation`.
- The slope world is covered by a mesh query test. It has no dedicated slope-walk acceptance gate.
- The lab does not implement network transport. It provides deterministic sessions with a fixed tick, fixed input, and `StateHash`.
- Visual mode draws reference geometry wireframes and the capsule. It does not draw a character skin.
