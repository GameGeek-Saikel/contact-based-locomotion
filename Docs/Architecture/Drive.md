# Drive model

The drive is the only authored force in CBL. A designer writes one signed contact row per
animation, limb, and contact index. The kernel turns the active rows into a per-limb plant and
delivers the row's signed impulse over the contact window.

## Row

| Field | Unit | Meaning |
|---|---|---|
| `friction` | coefficient | Minimum static friction the row demands; a report, not the runtime cone |
| `onset` | s | Delay after the first loaded tick before delivery starts |
| `impulse` | N s | Forward lobe in character coordinates: forward, right, up (up is zero) |
| `shape` | cumulative | Signed curve samples over the delivery window |

The row net is `G(1) * impulse`. A shape may take impulse back before it pushes or as a trailing
brake. Positive increments normalize to one; the last sample is the net share.

## Bank

The bake maps authoring names to numeric ids and writes a `Drive::Bank`: character limits,
media rows, external presets, policy, and at most 256 rows. The kernel reads the bank once.
`ValidateBank` checks magic, format, bounds, duplicates, and row validity. The host caches the
validated result and sets `StepInput::BankPrevalidated`; the step then checks the header only.

## Directive

`Drive::Directive` is the committed block for one tick:

```text
active animation ids       at most 4, numeric
Q16 weights                sum <= 65536; missing rows stay zero
contact index per limb     one of the binding's indices
release tick per limb      exclusive end of the window
```

Tick N runs the directive committed at the end of N-1. A draft never reaches the kernel.

## Resolution

For each limb the kernel blends the active rows:

```text
J_net    = sum_i w_i * G_i(1) * impulse_i
G(s)     = sum_i w_i * G_i(s)
onset    = round(sum_i w_i * onset_i / sum_i w_i)
window   = round(sum_i w_i * stance_i / sum_i w_i)
friction = max_i friction_i
```

A missing row contributes zero and the weights are not renormalized. The plant captures the
resolved rows at its first loaded tick; a later directive does not rewrite an open plant.

## Plant lifecycle

```text
first loaded tick   plant id = next, clock = 0
                    capture rows, onset, window
each loaded tick    clock += 1
enable tick         clock >= onset; sample net impulse and curve
each drive tick     deliver round(gross * (G(s_next) - G(s_now)))
plant loss          report WindupMiss or ImpulseShort
```

One clock, one window, one signed counter per plant. The host converts onset to whole ticks with
`ceil(onset * steps_per_second)`. The last tick flushes the remainder, so rounding cannot strand
a quantum.

## Curve and direction

```text
G(0)     = 0
G(i/L)   = curve sample at i/L
G(1)     = row net share
gross    = net / G(1)
J_tick   = round(gross * (G(s_next) - G(s_now)))
```

The world impulse is the row vector rotated by the accounted facing:

```text
J_world = J_forward * (cos yaw, sin yaw) + J_right * (-sin yaw, cos yaw)
```

The direction is the row's authored vector, not the input direction. The input selects the
animation and the phase.

## Friction cone

The brake is served first. The support and drive are scaled by one lambda per plant. A row whose
demand exceeds the material reports `GripDemand`; the runtime cone still uses the project
medium.

## Ground-strength support

The host supplies per-limb strength. The kernel derives a support force from the slope:

```text
F_gravity = m g sin(theta)
F_target  = min(F_max_i / share_i, F_gravity, P_peak_i / (v * share_i))
F_support += (F_target - F_support) * dt / (Tau_i + dt)
```

The support is a sustained impulse, shares the cone with the drive, and is disabled on flat
ground because `sin(theta) = 0`.

## Conformance gates

| Gate | Check |
|---|---|
| G1 | A level loop's cycle net is zero within one impulse quantum |
| G2 | A plant delivers the authored net, or reports the remainder |
| G3 | The same impulse on another mass gives `dv = J/m` within one speed quantum |
| G4 | Lowering `mu` never increases delivered tangential impulse |
| G5 | A window change without contact loss delivers the same net |
| G6 | No drive before the enable tick; an early close reports `WindupMiss` |
| G7 | No drive at or after the release tick |
| G8 | The fixed-point step hashes identically across supported tick rates |
| G9 | A source scan finds no target-speed field or servo |
| G10 | Phase rate is `speed / stride`, clamped at `cadence_max` |
| G11 | The transition brake stops from 8 m/s in 0.815 s at 1 g |
| G12 | The ledger closes within its documented quantum |
| G13 | Multi-plant braking never reverses the body |

## Source map

| Path | Content |
|---|---|
| `Cbl/Core/Drive/Bank.*` | Bank layout, validation, media, policy |
| `Cbl/Core/Drive/Directive.*` | Committed directives and validation |
| `Cbl/Core/Drive/Resolve.*`, `ResolvedRow.*` | Active-row blend into per-limb rows |
| `Cbl/Core/Drive/Plant.*`, `Curve.*` | Plant clock, window, and signed delivery |
| `Cbl/Core/Drive/TransitionBrake.*`, `Support.*` | Brake and ground-strength support |
| `Cbl/Core/Drive/Step.*`, `Energy.*` | Ordered step, integration, and ledger |
