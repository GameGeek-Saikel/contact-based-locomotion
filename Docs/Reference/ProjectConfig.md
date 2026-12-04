# Project config

ProjectConfig.toml is the project-wide authoring document: the character, the world, the analysis settings, and the
animation-to-contact binding. The contact rows live in [LocomotionProfile](LocomotionProfile.md).

## 1. Two authoring documents

| File | Format | Holds |
|---|---|---|
| ProjectConfig.toml | cbl.project | Character, tuning, medium, analysis settings, and the part-to-limb/contact binding |
| LocomotionProfile.toml | cbl.profile | One signed contact row per animation, part, and contact index; external programs |

The host bakes both documents into the drive bank. The project authors identity, tuning, media, analysis settings,
and the part binding. Stride, cadence, stance window, and clip entry speed are runtime measures: the host reads
them from the clip, its contact windows, and the achieved motion.

## 2. File format

The file starts with format = "cbl.project". The parser accepts line comments, bare or quoted dotted table names,
key = value, finite numbers, double-quoted strings, and number arrays.

    format = "cbl.project"

    [character]
    mass = 80.0
    turn_accel = 4.0
    pivot_rate = 180.0

    [tuning]
    tick_rate_hz = 60
    max_step_height_m = 0.22
    max_slope_cos = 0.7071067811865476

    [medium.ground]
    gravity_mps2 = 9.81
    mu_static = 0.9
    mu_kinetic = 0.9

    [anim."Walk_Fwd_Loop".part.left]
    bone = "foot_l"
    limb = 0
    contact_indices = [0]

## 3. Tables

### 3.1 character

| Key | Unit | Role |
|---|---|---|
| mass | kg | The only inertia and weight source |
| turn_accel | m/s^2 | Lateral acceleration limit of the turn |
| pivot_rate | deg/s | Maximum turn-in-place yaw rate |

The character's per-limb ground strength (`max_force`, `force_rise`, `peak_power`) is authored in
[Locomotion profile](LocomotionProfile.md); this table carries body identity and turn limits only.

### 3.2 tuning

tick_rate_hz, steps_per_second, max_step_height_m, max_slope_cos, stop_speed_mps, and slip_limit_m. The stop and slip
values are project limits and diagnostics. There is no actuator power key: a project that still carries
`power_budget_w` fails the bake as an unknown key.

### 3.3 medium.<name>

gravity_mps2, buoyancy, linear_drag_per_s, quadratic_drag_per_m, mu_static, and mu_kinetic. The kernel applies one
ground medium at a time. A project may declare 1..8 tables; the first is the default and the others are selectable
at run time (`--ground-medium N` in the Pure physics layer, or the ground-medium combo in its panel). `mu_static` and
`mu_kinetic` are the runtime supply; the profile's `friction` is the row's demand. A demand above the medium reports
`GripDemand`, and the contact cone may clip the row. The Studio preview does not apply the cone, so it can show a lower
slip than the runtime on the same profile.

The demo's default `[medium.ground]` uses 99999 for both coefficients, a no-clip debug supply; `[medium.dry_asphalt]`
is 0.9/0.9, `[medium.wet_asphalt]` 0.55/0.45, and `[medium.ice]` 0.1/0.05.

### 3.4 analysis

The Studio analysis settings used by the host's clip contact detection: contact_mode, contact_height_tolerance_m,
contact_exit_factor, contact_min_frames, sample_rate_hz, smoothing_frames, and the per-foot contact offsets. Missing
keys keep the Studio defaults.

### 3.5 anim.<id>.part.<part>

| Key | Required | Role |
|---|---|---|
| bone | no | Authoring bone label for the contact part |
| limb | yes | Limb channel the part drives |
| contact_indices | yes | Contact segments that exist for this part |

The animation ID is the semantic key. One part maps to exactly one limb channel, and two parts of one animation may
not share a channel. The profile may use a subset of the declared contact indices; it may not add an index the project
does not declare.

## 4. Derived measures

| Measure | Source |
|---|---|
| Stride, measured speed | The host measures the body-ground speed from the clip contact windows with the Studio's duration-weighted sole-centroid mean; a five-sample median removes the heel-to-toe roll, so a backward plant does not overstate the floor. The field primitive keeps its stride and the measured value. |
| Cadence limit, stance window | Neutral bake defaults (8 Hz, 1.0 s); the clip analysis supplies the contact windows, not these two values. |
| Loop entry | The measured clip speed. A steady loop's net impulse is zero; on a walkable slope the character strength supplies the gravity balance, so the loop holds the entered speed. A one-shot starts at rest. |
| Clip contacts | The host's analysis of the played clip with the analysis settings. |

LocomotionProfile rows use the animation, part, and contact-index keys; the project supplies the identity and the
parts. A profile row whose animation or part is absent is a load error.

## 5. Runtime role

| Stage | Use |
|---|---|
| Selection | The animation ID names the clip; the part selects the limb and contact segment. |
| Rows | The bank row is keyed by the numeric animation ID, limb channel, and contact index. |
| Plant | The clip contact windows or the contact plan supply the load/release tick; the stance window is only a fallback. |
| Phase | The field primitive's stride and the achieved speed set the phase rate. |
| Entry | A host that plays one loop enters it at the measured clip speed; a one-shot starts at rest. |
| Report | The slip ratio uses the field stride. |

The pure-physics layer is kernel-only: it loads the clip player, the drive bank, and the detected contact windows,
and runs the kernel drive step plus the raw clip pose. It derives the played action's support duty from those windows;
the kernel uses that duty with the character strength to cancel gravity on a supported gait. It does not run the PCMF
solve, the coupling scheduler, the plan, the anchors, or a pose correction. The fused and animation layers build the
PCMF binding view from the same baked data.

## 6. Load rules

- The project must contain character and tuning; a missing table or required key is a load error.
- Domain errors: mass <= 0, turn_accel <= 0, pivot_rate < 0; a non-finite or out-of-range tuning or medium value.
- A part must name a valid limb channel and a non-empty contact_indices list.
- A profile row must name an animation and a part the project declares, and one of that part's contact indices.
- A profile row's onset must be shorter than the bake stance window; with the neutral 1.0 s default the demo rows fit.
- A project part with no profile row is a load warning; it does not push.

## Related documents

- [Locomotion profile](LocomotionProfile.md): the contact rows this project names.
- [Drive bank](LdfSchema.md): the baked binary the kernel reads.
- [Demo](../Implementation/Demo.md): how the host loads and runs the two documents.
- [PCMF layer](../Implementation/PcmfLayer.md): how the fused and animation layers use the binding view.
