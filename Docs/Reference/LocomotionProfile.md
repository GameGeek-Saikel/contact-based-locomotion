# Locomotion profile

The designer's surface: one signed contact row per animation, contact part, and contact index, plus the character's
ground strength. The row states when the contact starts pushing, how hard it pushes, how the push is shaped over the
delivery window, and the minimum friction it needs. The character block states how much force the body can add to
cancel gravity and how fast that force can rise. The profile holds no speed, no state table, no bone name, and no
contact time; the project-wide identity and animation/part binding live in [Project config](ProjectConfig.md).

## 1. Who writes what

| Content | Owner |
|---|---|
| `[character]` and `[character.<limb>]`: body keys and per-limb `max_force`, `force_rise`, `peak_power` | Movement designer |
| `[anim.<id>.<part>.<index>]`: `friction`, `onset`, `impulse`, `shape` | Movement designer |
| `[external.<name>]`: a procedural whole-body impulse | Movement designer or gameplay/effects designer |
| [Project config](ProjectConfig.md): mass, turn limits, tuning, medium, analysis, and the animation/part binding | Technical artist and technical director |

The profile is normative as written. The project config carries the body identity, the world, and the binding the
profile names; see [Drive model](../Architecture/DriveModel.md).

## 2. File structure

- The root has one format tag, `format = "cbl.profile"`; any other root key is a load error.
- Supported TOML subset: line comments, bare or quoted dotted table names, `key = value`, finite numbers,
  double-quoted strings, and number arrays. Arrays may span lines.
- Three table classes: `[character]`, `[anim.<anim_id>.<part>.<contact_index>]`, and `[external.<name>]`. The character block carries all five keys; [Project config](ProjectConfig.md) remains authoritative for mass and turn limits.
- Tables may appear in any order; contact rows need not be adjacent.
- An unknown table or key, a duplicate table or key, or a non-finite number is a load error.

## 3. Tables and keys

### 3.1 `[character]`

`[character]` carries `mass`, `turn_accel`, and `pivot_rate`; the bake reads those three from
[Project config](ProjectConfig.md). Each limb has its own strength table `[character.<limb>]`; `left` and `right`
map to limbs 0 and 1. The limb IDs are the same IDs used by the binding.

| Key | Unit | Required | Default | Range | Role |
|---|---|---|---|---|---|
| `max_force` | body weight | no | `0` | `>= 0` | Maximum contact force this limb can use against gravity, as a multiple of `m g`; `0` disables its support |
| `force_rise` | s | no | `0` | `>= 0` | First-order time for this limb's compensation force to reach its target; `0` applies it in one tick |
| `peak_power` | W/kg | no | `0` | `>= 0` | Peak mechanical power of this limb per kilogram of body mass; caps its support force at the current speed; `0` disables the cap |

`max_force` is a capability, not a slope limit. The kernel derives the required up-slope force from the support
normal, the action's support duty, and the loaded limbs' shares, ramps it with `force_rise`, and caps it by
`max_force` and the friction cone. If the requested force cannot be delivered, the body decelerates and falls by the
ordinary drive integration; there is no authored angle and no separate fall rule.

### 3.2 `[anim.<anim_id>.<part>.<contact_index>]`

`<anim_id>` is the stable animation identifier from the project config. Use a quoted segment when the ID contains a
dot, a space, or another non-bare character. Do not sanitize the ID; it must match the asset.

`<part>` is a contact part the project config declares. `<contact_index>` is the per-part contact segment index
within one cycle, a decimal integer from zero. It is not a timestamp and not a global order across parts. The project
config declares the indices that exist; a row must use one of them.

One row describes one contact segment. A duplicate animation/part/index table is a load error.

| Key | Unit | Required | Default | Range | Role |
|---|---|---|---|---|---|
| `friction` | - | yes | - | `> 0` | Minimum static friction coefficient the row needs on its plant load |
| `onset` | s | yes | - | `>= 0`, below the bake stance window | Delay after the contact before the drive starts |
| `impulse` | N s | yes | - | Three finite components; the up component is zero | Gross forward lobe in character coordinates `[forward, right, up]` |
| `shape` | - | no | `[1]` | 1 to 16 finite values, each in `[-1, 1]` | Signed cumulative delivery over the window, sampled at equal normalized times |

`impulse` is the gross forward lobe, not the net contact impulse. The net is the last shape sample times `impulse`.

`shape` is the row's signed cumulative `G`. With `L` samples the curve passes through

```text
G(0)       = 0
G(i / L)   = shape[i - 1]        i = 1..L
G(1)       = shape[L - 1]
```

The curve is linear between samples. The bake scales the samples so the positive increments sum to one; the authored
values are therefore relative, and `impulse` sets the physical scale. The authoring sample count is the row's only
resolution: one sample is a constant delivery, four resolve three turns, and sixteen land exactly on the baked grid.

The row delivers the signed increment of its curve over each tick:

```text
J_tick = impulse * (G(u_k) - G(u_{k-1}))
```

A negative increment is a reverse lobe: the row takes impulse back before it pushes. The lowest sample sets the
reverse extent, the positive increments sum to the forward lobe, and the last sample is the net share. These properties
are part of the definition:

- `shape[L - 1]` lies in `(0, 1]`; a row always ends as a push.
- The curve may rise above its final sample and fall back. A negative tail is a reverse impulse at the end
  of the window; the row's net is still `G(1)` times its gross impulse.
- The samples are delivered gross, so a row with a large reverse lobe and a small net still states its shape
  in full. The runtime delivers `impulse * (G(s1) - G(s0))` per tick, not a share of a remaining denominator.

`friction` is the minimum static friction coefficient for the row's drive envelope on the plant load, not a material
name and not a project tuning value. The studio computes it from the solved drive envelope and the actual per-tick
load; the runtime cone uses the project material's `mu_s` and `mu_k`. A row demand above the material reports a grip
flag; it does not change the cone.

### 3.3 `[external.<name>]`

An external preset is a whole-body impulse bank. It bypasses contact and the cone; it never bypasses the energy
ledger.

| Key | Unit | Required | Default | Range | Role |
|---|---|---|---|---|---|
| `impulse` | N s | yes | - | Three finite components | Total impulse in character coordinates |
| `offset` | m | yes | - | Three finite components; the vertical component is ignored | Lever arm in character coordinates |
| `onset` | s | no | `0` | `>= 0` | Delay from trigger to application |
| `duration` | s | no | `0` | `>= 0` | Delivery window; zero applies in one tick |
| `shape` | - | no | `[1]` | 1 to 16 finite values, each in `[0, 1]`, non-decreasing | Non-negative cumulative delivery over the window |

An external shape carries no reverse lobe: every sample is non-negative and no sample is below the one before it, so
after the same normalization the last sample is one and the preset delivers its whole impulse forward. A reversing
impulse is written in the `impulse` vector, not in the shape.

The external preset does not reference an animation, a part, or a contact index.

## 4. Load rules

- A missing or foreign format tag, an unknown table or key, a duplicate table or key, a non-finite number, or a
  missing required key is a load error.
- Domain errors: `friction <= 0`; `onset < 0` or not shorter than the bake stance window; a shape with no samples,
  more than 16 samples, a value outside `[-1, 1]` for a contact row or `[0, 1]` for an external preset, a last sample
  of zero or below, or a decreasing external sample; a non-zero up component on a contact impulse; a negative or
  non-finite external `onset` or `duration`; a negative or non-finite per-limb `max_force`, `force_rise`, or
`peak_power`.
- Project references: the animation ID and the part must exist in the project config; the contact index must be in
  the part's `contact_indices`.
- A project part with no profile row is a load warning; it does not push. A profile row absent from the project is a
  load error.
- A file with no `[anim...]` table is an external-only fragment and drives nothing.
- A `friction` below the studio's computed minimum is a warning, not a load error.

## 5. Runtime reading

The bake copies the character capability into the bank's character block:

- `max_force` as each limb's body-weight force ceiling;
- `force_rise` as that limb's first-order loading time;
- `peak_power` as that limb's speed-dependent power ceiling.

The bake turns every row into a fixed-capacity bank row:

- the numeric animation, part, and contact-index identifiers;
- the stance window and the onset in physics ticks;
- the quantized impulse vector in `1/65536 kg m/s` per axis;
- the cumulative curve `G` at 17 normalized positions, signed Q16, resampled linearly from the authored shape;
- the friction demand, Q16;
- the limb channel.

The kernel never parses this file and never sees a name. The active rows are chosen at run time by a committed
`DriveDirective`; see [Drive model](../Architecture/DriveModel.md) sections 4 and 5. The directive carries the active animation
identifiers, their Q16 weights, the active contact index per limb, and the release tick per plant.

## 6. Example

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

[character.right]
max_force  = 3.0
force_rise = 0.08
peak_power = 14.6

[anim."Walk_Fwd_Loop".left.0]
friction = 0.59
onset    = 0.08
impulse  = [157.0, 0.0, 0.0]
shape    = [-0.15, 0.05, 0.45, 0.85]

[anim."Walk_Fwd_Loop".right.0]
friction = 0.59
onset    = 0.08
impulse  = [157.0, 0.0, 0.0]
shape    = [-0.15, 0.05, 0.45, 0.85]

[anim."Jog_Fwd_Loop".left.0]
friction = 1.73
onset    = 0.06
impulse  = [389.0, 0.0, 0.0]
shape    = [-0.20, 0.00, 0.50, 0.80]

[anim."Jog_Fwd_Loop".right.0]
friction = 1.73
onset    = 0.06
impulse  = [389.0, 0.0, 0.0]
shape    = [-0.20, 0.00, 0.50, 0.80]

[anim."Walk_Fwd_Loop".left.1]
friction = 0.31
onset    = 0.00
impulse  = [88.0, 0.0, 0.0]
shape    = [0.30, 0.70, 0.90, 1.00]

[external.explosion]
impulse  = [-300.0, -120.0, 0.0]
offset   = [0.0, -0.40, 0.0]
onset    = 0.0
duration = 0.0
shape    = [1.0]
```

`Walk_Fwd_Loop` row 0 is a support stance that takes a little impulse back and then pushes; row 1 is a pure forward
ramp. `Idle_Loop` lists no contact rows; it is the rest animation. The values are illustrative.

## Related documents

- [Project config](ProjectConfig.md): character, world, analysis, and the animation/part binding.
- [Drive model](../Architecture/DriveModel.md): the plant, the signed drive, the transition brake, the cone, and the energy ledger.
- [Drive numbers](../Architecture/DriveNumbers.md): derivations, worked tables, conformance gates.
- [Drive bank](LdfSchema.md): the baked per-animation bank, its curve samples, and validation.
- [Numeric model](NumericModel.md): quanta, fixed point, and the row counter.
