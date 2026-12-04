# Drive model

How a designer's signed per-animation contact impulse becomes body velocity, how the active rows are selected, and how
the kernel brakes a body that has no movement input. This page is the normative definition of the drive channel: the
terms, the order, the accounting, and the invariants. The authoring surface is
[Locomotion profile](../Reference/LocomotionProfile.md); the derived numbers and the conformance gates are in
[Drive numbers](DriveNumbers.md).

## 1. Position in the system

Three layers, one writer per quantity:

| Layer | Owns | Reads the profile as |
|---|---|---|
| Kernel | Horizontal position and velocity, contact and load, drive, transition brake, cone, collision, accounted facing | The active rows for the committed directive |
| Coupling | The typed contract, the directive slot, prediction, correction, the plan and motion ledgers | Nothing; it transports the per-limb report and commits the directive |
| Animation | Pose, phase, the contact plan, anchors, the next directive proposal | Phase rate from the achieved speed; row choice from the pattern |

The designer states the signed contact impulse. The kernel resolves contact, load, the transition brake, the cone, the
collision, and the energy ledger. No other component writes horizontal velocity. See
[Overview](Overview.md) for the layer contract and [Frame pipeline](FramePipeline.md) for the stage order.

## 2. Data sources

| Source | Owner | Content |
|---|---|---|
| Locomotion profile | Movement designer | Per-animation rows: `friction`, `onset`, `impulse`, `shape` |
| Project config | Technical artist and technical director | Character, world, analysis, animation identity, and part-to-limb/contact binding |

The profile is the only designer surface and is normative as written. The project config carries the character, the
world, and the binding the profile names. Stride, cadence, stance, and loop speed are derived at bake time. A value
that appears in neither document does not exist.

`friction` is authored per contact row; the 2% load margin is a constant. The transition brake is not a fourth source
and not a row: its acceleration is `a_b = 1.0 * g_medium`, with `g_medium` from the project tuning.

## 3. Vocabulary

| Term | Meaning |
|---|---|
| Contact | A sole point the kernel confirms as loaded, with a normal load and a friction capacity |
| Contact index | The per-part contact segment within one animation cycle; the binding declares which indices exist |
| Drive row | One signed contact impulse for one animation, one part, and one contact index |
| Plant | One continuous confirmation of one limb's contact, from the first loaded tick to loss. Every plant has an id |
| Limb clock | Ticks since the current plant started |
| Onset | The delay after the first loaded tick before the row starts delivering |
| Enable tick | The first tick whose limb clock reaches the onset; the drive window opens |
| Delivery window | The ticks in `[enable tick, release tick)`; the release tick is exclusive |
| Forward lobe | The authored `impulse` vector in character coordinates; the row's gross forward delivery |
| Reverse lobe | A negative increment of the row's shape; the row takes impulse back, either before its push or as a trailing brake |
| Net impulse | `G(1) * impulse`, the signed total the plant delivers |
| Shape | The authored signed cumulative `G`, sampled at equal normalized times |
| Curve samples | The baked Q16 table of `G` that the kernel interpolates |
| Remaining | The part of the net impulse this plant has not delivered yet, in impulse quanta |
| Transmission | Delivered net over authored net for one plant; the cone loss is reported beside it |
| Transition brake | The kernel's one-gravity removal of speed with no movement input or on an intent-direction change. Not authored |
| Drive directive | The committed block that names the active animation IDs, their Q16 weights, the active contact index per limb, and the release tick per plant |
| Resolved row | The per-limb blend of the active rows for one contact index |

## 4. Selection and the drive directive

The animation layer selects the active animation or animations and their weights; the PCMF matrix supplies one weight
per active animation. The contact plan supplies the active contact index for each limb and the release tick for each
plant. The coupling packs those into one `DriveDirective`:

```text
active animation IDs          Max 4, numeric, no names
Q16 weights                   sum <= 65536, missing rows are zero and are not renormalized
contact index per limb        one of the binding's indices for that part
release tick per limb         exclusive end of the plant window, when the plan supplies one
```

The animation proposes the directive for the next tick. The coupling validates it against the corrected report and
commits it at the tick boundary. Tick N runs the directive committed at the end of N-1. A draft, a predicted contact,
or a client-local selection never reaches the kernel. The first tick, teleport, rollback, and a missing directive use a
bootstrap directive with no active animation; the body then has no drive.

The kernel does not read a clip name, a bone name, or a float weight. The directive is a fixed-capacity POD block; see
[Motion contract](Contract.md).

## 5. Row resolution

For each limb, the kernel resolves the active rows into one `ResolvedRow`:

1. For every active animation with weight `w_i`, look up the row `(animation, limb channel, contact index)`. A
   missing row contributes zero; the remaining weights are not renormalized.
2. Blend the net impulse vector: `J_net = sum_i w_i * G_i(1) * impulse_i`.
3. Blend the cumulative curve: `G(s) = sum_i w_i * G_i(s)`. A missing row contributes zero.
4. Blend the onset: `onset = round(sum_i w_i * onset_i / sum_i w_i)`. If no row contributes, the plant is invalid.
5. Blend the window: `window = round(sum_i w_i * stance_i / sum_i w_i)`, used only when the directive supplies no
   release tick.
6. The friction demand is `max_i friction_i` over the contributing rows; it is a report and a design check, not a
   runtime cone parameter.

The plant captures the resolved row at its first loaded tick, including the row references and their weights. It reads
the onset and the window then; at the enable tick it evaluates the net impulse and the curve from the captured rows. A
later directive does not rewrite an open plant; it applies to a new plant. This is the plant's window independence:
the same authored net is delivered over the window, and a directive change does not rewrite a plant already in
progress.

If the contact index changes for a limb, the current plant closes and a new plant opens on the next confirmed contact.
The plant never carries one contact index while the directive names another.

## 6. Plant lifecycle

```text
first loaded tick   plant id = next, clock = 0
                    capture the resolved rows and their weights
                    sample onset and window
                    enabled = false
each loaded tick    clock += 1
enable tick         enabled = enabled or (clock >= onset)
                    evaluate the net impulse vector and the curve from the captured rows
                    remaining = round(J_net / qJ) per axis
each drive tick     signed gross curve increment over the tick
plant loss          report WindupMiss if not enabled,
                    ImpulseShort if remaining is not zero
```

The host converts the onset to whole ticks with `ceil(onset * steps_per_second)`: the authored value is a "no delivery
before this time" bound, so the bake must not round it down and start delivery up to half a tick early. The drive
switch opens on the first loaded tick whose limb clock reaches that count, so an onset of zero opens on the first loaded
tick. The pre-enable ticks deliver nothing. The Studio preview uses the same ceil rule, so both replays enable a plant on
the same tick.

One clock and one window per plant. The result net is quantized once at the enable tick. The per-tick share is signed,
so a row's reverse lobe takes impulse back, before the push or at the end of the window. There is no second clock and no second drive channel: a contact
neither slows nor accelerates the body outside the row window and the transition brake.

The transition brake is not a plant. It is served by the kernel from the movement input and the loaded contact, and it
owns no counter, no window, and no enable switch.

## 7. Drive delivery

The shared shape starts at zero, may take impulse back, and ends at the net share:

```text
G(0)      = 0
G(i / L)  = shape[i - 1]        i = 1..L
G(1)      = shape[L - 1]        in (0, 1]
```

The curve is linear between samples. The samples normalize so the positive increments sum to one, which makes
`impulse` the gross forward lobe and the last sample the net share. The curve may rise above its final sample and
fall back, so a row can decelerate at the end of its window; `G(1)` stays positive. A blended row keeps
`G(s) = sum_i w_i * G_i(s)`, so its net uses the same weights. The curve is sampled at normalized time, not at a
fixed fraction of the remainder: the bake resamples it at 17 normalized positions and the kernel interpolates between
them. The authored samples are the definition; the baked table is the runtime form.

The gross impulse is delivered as the signed curve increment:

```text
gross      = net / G(1)                                               kg m/s, per axis
s_k        = (tick - enable) / max(release_tick - enable, 1)          clamped to [0, 1]
J_tick     = round(gross * (G(s_(k+1)) - G(s_k)))                    signed quanta, per axis
delivered += J_tick
remaining  = net - delivered                                          per axis
```

The last tick of the window flushes `remaining`, so rounding cannot strand a quantum. A negative increment is a
reverse impulse; the delivered counter can rise above the net during a leading reverse lobe and returns to zero at
the end. `release_tick` is the exclusive end of the delivery window. The coupling resolves one release tick per limb from the applied plan first; without a plan the resolved
window's stance ticks supply the fallback.

A host may open a plant for a stance that began before the visible cycle. It passes the Q16 curve share the stance
already delivered; `Delivered` starts at that share, `Remaining` is the rest of the net, and the curve spreads from
the seed to the release tick. The seed is the host's statement of the pre-cycle part; the kernel still uses one clock,
one window, and the last-tick flush.

The share is added along the row's impulse vector, rotated by the body facing at the start of the tick. It is not
added along the intent direction. The intent selects the animation and the phase; the row decides where the contact
pushes. A backward or strafe row therefore pushes backward or sideways without a separate force channel.
In world coordinates, with facing `(cos yaw, sin yaw)` and the L-frame right `(-sin yaw, cos yaw)`,
`J_world = J_forward * (cos yaw, sin yaw) + J_right * (-sin yaw, cos yaw)`.

Four properties are part of the contract:

- **Total.** The sum over the window equals the authored net, or the undelivered part is reported as `ImpulseShort`.
  At the last tick the whole remainder leaves, so rounding cannot strand a quantum.
- **Sign.** A negative share is a reverse lobe: the row takes impulse back, before the push or as a trailing brake. `remaining` rises above
  the authored net during that lobe and returns to zero.
- **Window independence.** A directive change that shortens the window re-targets the same cumulative; one that
  extends it spreads the remainder further. Neither changes the total. A contact loss before the release tick reports
  the shortfall.
- **Quantization.** The counter is whole quanta of `1/65536 kg m/s`. The share rounds to a quantum and the last tick
  takes the remainder, so a plant neither loses nor gains a quantum and replay stays bitwise.

Delivered impulse equals `J_tick` before the cone and the surviving part after it. The difference is reported.

## 8. The transition brake

The kernel removes speed at one medium gravity in two cases, and only while a contact is loaded:

```text
no movement input       drop = min(|v|, a_b * dt)                 opposite the velocity
intent direction change r    = u_old - (u_old . u_new) u_new      the retired direction
                        drop = min(|v . r_hat|, w * a_b * dt)     opposite the retired momentum
```

`u_old` and `u_new` are the previous and current unit movement directions, `w` is the state-change weight in
`(0, 1]`, one at the default, and `r_hat` is the unit vector of `r`. The direction-change case retires only the old
component: it is the extra deceleration a diagonal change needs, and it leaves the component along `u_new` untouched.
A clip or pattern change alone does not trigger the brake; only a change of the movement intent does.

The brake is a body-level contact impulse. Its demand is distributed over the loaded plants in proportion to their
normal load:

```text
N_total = sum_i N_i                         loaded, gate-open plants
J_brake,i = -drop * (N_i / N_total) * d_hat
sum_i |J_brake,i| <= drop <= min(|v|, a_b * dt)
```

With no loaded plant the demand is zero. The per-plant share is then clipped by that plant's cone in section 9; a share
the cone cannot serve reports `BrakeClipped`. The brake is served before the drive in the same cone, books
`ContactWork`, never regenerates, and never reverses the body: the `min` with `|v|` is the stopping impulse, and the
sum is capped at `|v|`, not per plant. This is the rule that prevents multiple loaded plants from over-braking.

The kernel keeps the previous movement-intent direction and the previous movement-input presence in its persistent
drive state. The direction-change case compares the previous and current unit intent; a first tick, a teleport, or a
rollback clears the previous intent and applies the no-input rule only.
The profile does not author the brake, the binding does not name it, and the animation does not propose it. The brake
is a kernel term.

## 9. The contact cone

The transition brake, the ground-strength support impulse, and the authored drive act on the same loaded contacts,
so they consume one friction budget. The cone is applied once per plant, to their resultant, and the brake is served
first:

```text
cap_i = mu_s * N_i * dt               sticking
cap_i = mu_k * N_i * dt               sliding
1  the brake share is clipped to cap_i
2  the support and drive share is scaled by the largest lambda in [0,1] with
   |J_brake,i + lambda * (J_support,i + J_drive,i)| <= cap_i
3  (1 - lambda) * (J_support,i + J_drive,i) is reported as FrictionClip and never reaches the body
```

`N_i` is the load of the plant: the loaded sole points of the limb, summed. The cap is computed once per plant and
applied to the resultant, never to the two terms separately.

The row's `friction` is a demand, not the material value. The runtime uses the project material's `mu_s` and
`mu_k`; when the material is below the row's demand, the plant reports `GripDemand` and the cone still solves with the
material value. The studio's load check uses the demand to warn before the run.

A sliding point delivers at the kinetic cap; the slip is recorded on the plant's anchor. Stick returns only when the
slip is zero and the demand is back inside the static cone, with hysteresis.

## 10. Slope, gravity, and medium

While at least one contact is confirmed, the slope contributes its tangential impulse through the gravity channel, not
through the drive:

```text
J_gravity = m * g * sin(theta) * dt    along the down-slope tangent, only with a confirmed contact
```

It books to `GravityWork`. Without a contact the horizontal momentum is carried at constant speed: flight is out of
scope and the vertical channel is accounted, not ballistic.

The medium supplies gravity, linear damping, quadratic drag, and the friction coefficients. The drive path passes zero
gravity and the medium's linear damping to the integrator, and the quadratic drag coefficient is carried as data but is
not integrated. Linear damping books to `DampingWork`; it is never hidden.

On level ground a steady loop balances to zero net impulse. On a slope the same loop also has to cancel the gravity
impulse over the cycle, `m * g * sin(theta) * T_cycle` up-slope, or the body gains speed by that impulse over the mass
each cycle. The transition brake holds a descent with no movement input: `a_b = g` exceeds `g * sin(theta)` for every
slope the model accepts.

### 10.1 Ground strength

A character does not need a different slope row for every grade. The kernel bank keeps scalar fallback caps, while
the host supplies per-limb capabilities:

```text
F_max_i = max_force_i * m * g                maximum support force of limb i, N
Tau_i   = force_rise_i                       first-order loading time of limb i, s
P_peak_i = peak_power_i * m                 peak mechanical power of limb i, W
```

`max_force_i = 0`, `P_peak_i = 0`, or `SupportDuty = 0` disables the corresponding bound. The host supplies
`SupportDuty`, the fraction of the action's cycle with at least one loaded plant, and may extend the support load
with measured short-duty contact. The kernel derives the demand each tick:

```text
theta        = angle between the support normal and +Z
F_gravity    = m * g * sin(theta)
F_target     = min(F_max_i / share_i, F_gravity / SupportDuty, P_peak_i / (v * share_i))
F_support   += (F_target - F_support) * dt / (Tau_i + dt)
F_support    = min(F_support, max(0, F_max - row force))
```

The minimum is over loaded limbs; `share_i` is the limb's normal-load share. Per-limb `F_max_i` and `Tau_i` are
weighted through that share. When the host has no per-limb capability, the scalar bank values act as fallback.
The force direction is the up-slope horizontal tangent, `-(normal_x, normal_y) / |normal_h|`. It is distributed over the
loaded plants by normal load. The support impulse is added to the drive before the cone, so it shares the friction
budget with the brake and the authored row: the cone may clip it, and if the resulting cycle impulse is below gravity
the body decelerates and falls by the ordinary integration. There is no authored angle and no separate fall branch.

On flat ground `sin(theta) = 0`, so the support force is zero and every row behaves exactly as before. On a walkable
slope the row set keeps its flat net; the support force pays the gravity term; a run with `SupportDuty < 1` gets a
larger force during its shorter support phase. The maximum sustainable grade is an output of `F_max`, `Tau`, the action's
support duty, the row force, and the cone, not a profile parameter.

## 11. Impulse delivery

The authored row delivers its signed impulse in full. Its only limits are the friction cone (§9) and the slope gravity
(§10). The automatic support impulse is additionally capped by the per-limb `max_force`, `force_rise`, the limb's
`peak_power` at the current speed, the row force headroom, and the same cone. There is no actuator power budget for the
authored drive: no power or energy value scales, clips, or gates an authored row impulse. A huge authored impulse, even
`1e14 kg m/s`, reaches the body unchanged when the cone does not bind; the support term never replaces the authored net.

`J_drive . v + |J_drive|^2 / (2m)` still books to `ActuatorWorkIn`. The energy ledger measures; it never limits.

## 12. Forced impulse and the angular channel

An external impulse bypasses contact, friction, the cone, and the medium because it is not the character's power.
It does not bypass the energy ledger.

```text
dv = J_ext / m
dL = (r x J_ext)_z          I_zz = 0.15 m^2 * m
```

The kernel frame is L (`+X` forward, `+Y` right, `+Z` up), so yaw is the `z` component. `J_ext` is in world coordinates and `r` is the offset in character coordinates rotated into world; the vertical
component of `r` is ignored and reported as `OffsetIgnored`. The coefficient 0.15 carries units of m^2: it is a
squared radius of gyration, so `I_zz` is an inertia in kg m^2. `dL` enters `YawImpulseIn` and is clipped by
`YawCap` (`YawCapClipped`). Work books to `ForcedWork`.

The profile's external preset carries an `onset`, a `duration`, and a `shape`. The coupling resolves the preset into a
per-tick `ExternalImpulse` block; the kernel applies that block. The kernel does not hold the preset program.

## 13. The energy ledger

Every body channel books its work in a fixed quantum of `1/1024 J`. The ledger has these rows:

| Row | Sign | Source |
|---|---|---|
| `ActuatorWorkIn` | `>= 0` | Drive work booked by the ledger; accounting only |
| `GravityWork` | signed | Slope gravity work |
| `ContactWork` | signed | The transition brake, and the drive's negative (reverse-lobe) work |
| `BrakeWork` | `<= 0` | An explicit actuator brake; zero in the contact model |
| `FrictionDissipation` | `>= 0` | Sliding friction work at the contact points; never regenerated |
| `ContactImpactLoss` | `>= 0` | Collision normal impulse loss |
| `ForcedWork` | signed | External impulse work |
| `DampingWork` | `<= 0` | Medium linear damping work |
| `RegenStored`, `RegenWorkIn` | `>= 0` | Separate regeneration rows; not in the body closure |
| `LiftWork`, `LiftActuatorBudget` | `>= 0` | Separate height-plan rows; not in the body closure |

The ground-strength support impulse is part of the drive resultant, so it books with the drive: positive work in
`ActuatorWorkIn`, negative work in `ContactWork`. It does not add a ledger row.

The body closure is:

```text
delta_K = ActuatorWorkIn + GravityWork + ContactWork + BrakeWork + ForcedWork + DampingWork
          - FrictionDissipation - ContactImpactLoss
```

The rows are booked in channel order so the closure is exact by construction, not by a residual fudge:

```text
1  brake       v1 = v0 + J_brake / m;   ContactWork      += K(v1) - K(v0)
2  drive       v2 = v1 + J_drive / m;   if K(v2) >= K(v1) ActuatorWorkIn += K(v2) - K(v1)
                                        else               ContactWork    += K(v2) - K(v1)
3  friction    v3 = v2 + J_friction / m; FrictionDissipation += K(v2) - K(v3)
4  gravity     v4 = v3 + J_grav / m;    GravityWork      += K(v4) - K(v3)
5  forced      v5 = v4 + J_forced / m;  ForcedWork       += K(v5) - K(v4)
6  damping     v6 = v5 / (1 + k dt);    DampingWork      += K(v6) - K(v5)
7  collision   v7 = slide(v6);          ContactImpactLoss+= K(v6) - K(v7)
```

The passive contact solve supplies `J_friction` and books the sliding work. When a host has no passive friction
impulse, the row is zero and the step is a no-op. The drive cone is a capacity on the drive and the brake; it is not a
second friction impulse.

The cone clip is not a work row. A clipped impulse never reaches the body, so it cannot dissipate body energy. The
kernel reports the clipped impulse magnitude as `ClippedWork` (a diagnostic) and books only the admitted work. Booking
`|J_clip| * |v|` as friction would subtract energy the body never received.

The integer ledger quantizes each row once. The closure is checked every tick; a residual larger than one work quantum
per booked body row plus one sets `ClosureMismatch`. A brake-only tick never raises body energy, and kinetic energy
never goes negative.

The transition brake books `ContactWork` and never regenerates. Friction and impact never feed `RegenStored`. Only an
explicit actuator brake may feed `RegenStored`.

## 14. Facing

The turn channel writes facing as an accounted quantity: `dL = tau * dt`, entered in the angular ledger. It never
consumes the friction cone and never changes speed. The rate follows the achieved speed:

```text
omega_pivot = pivot_rate * pi / 180        rad/s
omega = min(turn_accel / max(|v|, v_eps), omega_pivot)
R = max(v^2 / turn_accel, v / omega_pivot)
```

The channel does not rotate the velocity vector. A change of travel direction is produced by the drive along the row's
impulse vector inside the cone, and the retired component is removed by the transition brake, so a hard turn skids and
the skid is measured. `TurnSlip` compares the requested turn with what `mu * g` could support and is a diagnostic, not
a limiter.

The angular ledger closes: `delta YawMomentum = YawImpulseIn + ReactionImpulse + ContactTorqueImpulse`, with
`ContactTorqueImpulse = 0` because contact torque is not modeled.

## 15. Per-tick order

```text
 1  input          the host's windowed samples merge into one InputSnapshot
 2  intent         unit direction, magnitude, movement-input presence, turn request
 3  directive      the committed DriveDirective for N
 4  contact        the host probe evidence becomes the contact budget and the per-limb load
 5  resolve        the active rows blend into one ResolvedRow per limb
 6  plants         open, advance, enable, close; sample onset, net impulse, and curve
 7  brake          the transition brake, distributed by normal load
 8  support        the strength-limited up-slope force, ramped and distributed by load
 9  demand         the signed curve share per plant
10  cone           one resultant per plant; brake first, then support and drive scaled
11  gravity        the slope impulse with a confirmed contact
12  forced         the external impulse and its yaw term
13  integrate      v += (J_brake + J_support + J_drive + J_gravity + J_forced)/m;
                   drive and support are sustained: p += 0.5 * (v0 + v1) * dt
14  slide          collide and slide
15  facing         the accounted turn channel
16  write          quantized state, plant counters, energy and angular ledgers, report
```

Stages 8 to 10 run inside the contact solve: the support force needs the load, and the cone needs both. The order is part
of the contract; reordering changes the result for the same input. The drive direction uses the accounted facing at the
start of the tick; the facing write at stage 15 applies to the next tick. The external impulse's yaw lever uses the
same start-of-tick facing.

## 16. Report

The per-limb block carries the plant record and its flag bits ([Motion contract](Contract.md)); the other channels
carry their own flags. The per-tick drive evidence also carries `Lambda` and `Traction`, the tangential
impulse the cone allows this tick, beside the plant record.

| Channel | Field | Trigger |
|---|---|---|
| Per-limb | `Valid`, `Sliding`, `Enabled`, `ContactIndex` | The plant record is valid, at the kinetic cone, switch open |
| Per-limb | `WindupMiss` | The plant ends before the switch opens; the close record carries the id and the undelivered impulse |
| Per-limb | `ImpulseShort` | The plant ends with net impulse outstanding; `Remaining` is the amount |
| Per-limb | `FrictionClip` | The cone removes drive or brake; the per-tick `lambda` is in the drive evidence |
| Per-limb | `GripDemand` | The row's friction demand exceeds the material value |
| Per-limb | `AnchorSlip` | The point slides during the plant; `Slip` is the absolute distance |
| Per-limb | `Transmission` | Every plant close: delivered net over authored net, Q0.15 |
| Drive step | `TransitionBrake` | Impulse quanta the transition brake served this tick |
| Drive step | `BrakeClipped` | The friction cap removed part of the transition brake |
| Drive step | `SupportAssist` | The strength support channel was active this tick |
| Drive step | `SupportLimited` | The strength or row-force headroom clipped the support target |
| Per-limb | `SupportClipped` | The friction cone removed part of the support share |
| Drive step | `ClippedWork` | The cone removed drive; a diagnostic, not a ledger row |
| Phase | `CadenceClamped` | The phase reaches the binding's maximum cadence |
| Facing | `TurnSlip` | The requested turn exceeds what friction supports |
| Drive step | `OffsetIgnored` | The external impulse carries a vertical lever arm |
| Drive step | `YawCapClipped` | The external yaw impulse exceeds the cap |

`Transmission` is the delivered net projected on the authored net, over the authored net. A fully delivered row with a
reverse lobe reads 1; the reverse lobe is authored work, not a shortfall. Slope and medium are booked separately, so a
slope loss is never read as a friction loss.

## 17. Invariants

| # | Invariant |
|---|---|
| I1 | The kernel is the only writer of horizontal velocity; the profile is data and the animation is a proposal |
| I2 | No drive and no transition brake without a confirmed contact |
| I3 | The delivered net impulse equals the authored net impulse, or the shortfall is reported |
| I4 | One clock per plant; the drive starts at the enable tick; the plant delivers the authored net |
| I5 | The transition brake is dissipative, never reverses the velocity, and never regenerates |
| I6 | One cone per plant on the resultant; the brake is served first, the drive is scaled by lambda |
| I7 | No kernel path reads a target speed; the speed has no setpoint |
| I8 | The drive direction is the row's impulse vector, not the intent direction |
| I9 | The row counter is signed whole quanta and does not drift; its total is the authored net |
| I10 | Every clipped impulse is reported; the energy ledger closes within its documented quantum |
| I11 | The turn channel never writes velocity and never changes speed |
| I12 | A steady loop has zero net contact impulse over the cycle, up to the slope's gravity impulse |
| I13 | Tick N runs only the directive committed at the end of N-1; a draft never runs |
| I14 | The fixed-point drive path is bitwise across supported platforms; the PCMF is pose and proposal only |

## 18. Limits

- Upright, yaw-only, quasi-static load. No pitch, roll, falling, landing impulse, or contact torque.
- No ballistic flight: without a contact the horizontal velocity is carried; the vertical channel is accounted.
- No second drive channel and no per-row brake rate. The row's reverse lobe is part of its signed shape; the transition
  brake is a kernel term.
- The row's impulse vector is authored in character coordinates; the animation's foot motion never changes it.
- A row's `friction` is a demand, not the runtime material; the runtime cone always uses the project tuning.
- The transition brake is the only body brake in this model. An explicit actuator brake, if a host adds one, books
  `BrakeWork` and feeds `RegenStored` only through that row.
- The animation's selection and plan are authoritative inputs; a client-local or drafted selection never moves the
  body.

## Related documents

- [Locomotion profile](../Reference/LocomotionProfile.md): the designer's rows.
- [Project config](../Reference/ProjectConfig.md): character, world, analysis, identity, and parts.
- [Drive numbers](DriveNumbers.md): derivations, tables, and gates.
- [Kernel](Kernel.md): the contact solve this channel plugs into.
- [Frame pipeline](FramePipeline.md): the full tick.
- [Motion contract](Contract.md): the directive, the resolved row, and the per-limb channels.
- [Numeric model](../Reference/NumericModel.md): the integer counter and the energy ledger.
