# Data formats

CBL has one authoring pair and one runtime bank. The pair is human-readable TOML; the bank is a
POD block baked from the pair. Units are SI: meters, seconds, kilograms, newtons, and N s.

## `LocomotionProfile.toml`

Format tag: `cbl.profile`. The profile owns the contact rows.

```toml
format = "cbl.profile"

[character]
mass       = 80.0
turn_accel = 4.0
pivot_rate = 180.0

[character.left]
max_force  = 3.0
force_rise = 0.08
peak_power = 14.6

[anim."Walk_Fwd_Loop".left.0]
friction = 1.12
onset    = 0.0
impulse  = [-48.41, 0.01, 0.0]
shape    = [0.0081, -0.4516, -0.3027, 0.1261]
```

| Field | Unit | Rule |
|---|---|---|
| `friction` | coefficient | Positive; a design demand, not the runtime cone |
| `onset` | s | `0 <= onset < stance` |
| `impulse` | N s | Character frame: forward, right, up; up is zero for a contact row |
| `shape` | relative cumulative | Signed samples; the bake scales positive increments to one |

The bake samples the authored shape over 16 intervals and stores 17 Q16 values. It sets runtime
sample 0 to zero, so the kernel curve always integrates the full net share. The row net is the
last runtime sample times `impulse`.

`max_force` is a body-weight multiple, `force_rise` is seconds, and `peak_power` is W per kg.

## `ProjectConfig.toml`

Format tag: `cbl.project`. It owns character, tuning, media, analysis, and the animation-to-limb
binding.

```toml
format = "cbl.project"

[tuning]
tick_rate_hz        = 60
steps_per_second    = 60
stop_speed_mps      = 0.05
slip_limit_m        = 0.08
max_step_height_m   = 0.22
max_slope_cos       = 0.7071067811865476

[medium.ground]
gravity_mps2 = 9.81
buoyancy = 0.0
linear_drag_per_s = 0.0
quadratic_drag_per_m = 0.0
mu_static = 99999.0
mu_kinetic = 99999.0

[analysis]
contact_mode               = "any"
contact_height_tolerance_m = 0.005
contact_exit_factor        = 1.0
contact_min_frames         = 2
sample_rate_hz             = 120

[anim."Walk_Fwd_Loop".part.left]
bone = "foot_l"
limb = 0
contact_indices = [0]
```

| Block | Content |
|---|---|
| `[character]`, `[character.<limb>]` | Mass, turn limits, per-limb strength |
| `[tuning]` | Tick rate, stop speed, slip limit, step height, slope cosine |
| `[medium.<name>]` | Gravity, drag, buoyancy, static and kinetic friction |
| `[analysis]` | Contact detection settings shared with the Studio |
| `[anim."<id>".part.<part>]` | Bone, limb channel, and contact indices |

## Drive bank

`Drive::Bank` is the runtime form. It contains:

| Block | Capacity | Content |
|---|---|---|
| `Character` | 1 | Mass, turn limits, support strength |
| `Rows` | 256 | Key, stance, onset, impulse, curve, friction |
| `Media` | 8 | Gravity, drag, buoyancy, friction |
| `Externals` | 8 | Preset impulse, lever, onset, duration, curve |
| `Policy` | 1 | Stop speed, slip limit, step height, slope cosine, tick rates |

The bank has no text. Keys are numeric `AnimId`, `PartId`, `LimbChannel`, and `ContactIndex`.
`ValidateBank` checks magic, format, counts, character, rows, media, externals, policy, and
duplicate keys. The host validates once and sets `StepInput::BankPrevalidated`.

## `cbl.contact-analysis`

The host and the Studio can write the detected clips for a per-clip diff:

```toml
format = "cbl.contact-analysis"

[meta]
version = 1
source = "UAL1+UAL2+UAL_Expanded"

[clip."Walk_Fwd_Loop"]
duration = 1.333333
speed = 0.979745
velocity_x = -0.979745
velocity_y = -0.000000
loop = 1

[clip."Walk_Fwd_Loop".contact."0"]
foot = 0
start = 0.000000
end = 0.833333
```

The document is a diagnostic. The runtime reads the profile and project files, not this dump.
