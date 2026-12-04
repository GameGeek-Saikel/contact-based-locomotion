# Glossary

The terms used by the architecture. A term has one meaning across the kernel, the coupling layer, and the animation
layer.

| Term | Meaning |
|---|---|
| Accounted channel | A channel the kernel writes with an explicit writer, budget, and fallback, but does not claim as contact physics: height, facing, collision slide, display root |
| Actuator work | Drive work booked as `ActuatorWorkIn`; accounting only, never a limit |
| Authoritative | The single writer of a quantity; no other layer may write it |
| Bank | The baked, read-only per-animation rows and tuning the kernel reads |
| Binding | The technical artist's per-animation data: part, bone, limb, contact indices, stride, cadence, stance window, sole points |
| Canonical state | The 48-byte quantized body state; the only displacement truth |
| Contact budget | The per-point normal load and friction capacity admitted from the host probe evidence |
| Contact index | The per-part contact segment within one animation cycle |
| Contact key | The stable identity of a contact point in the snapshot |
| Contact plan | The animation's short-horizon foothold and support schedule; committed through the directive |
| Coupling | The layer that owns the contract, the directive slot, prediction, correction, and the ledgers |
| Curve cumulative | `G(s)`, the signed share of the forward lobe delivered by normalized time `s`; the baked form of a row's shape |
| Delivered impulse | The signed impulse a plant actually delivered after the cone |
| Delivery window | The ticks in `[enable tick, release tick)` |
| Directive | The committed block naming the active animations, Q16 weights, contact indices, and release ticks |
| Display root | The render-only transform above the canonical body proxy |
| Drive bank | The baked rows the directive addresses |
| Drive row | One signed contact impulse for one animation, part, and contact index |
| Enable tick | The first tick whose limb clock reaches the onset |
| Energy ledger | The integer work rows and their closure |
| External impulse | A whole-body impulse that bypasses contact but not the ledger |
| Forward lobe | The authored `impulse` vector; the row's gross forward delivery |
| Friction cone | The per-plant capacity `mu * N * dt` applied to the brake and drive resultant |
| Grip demand | The row's minimum friction demand, compared with the material; a report, not a cone input |
| Host probe | The host's collision and support evidence for one tick |
| Impulse quantum | `1/65536 kg m/s` |
| Intent | The per-tick direction, magnitude, movement-input presence, and turn request; never a body write |
| Limb channel | The per-limb identity used by the bank and the plant |
| Limb clock | Ticks since the plant's first loaded tick |
| Load share | The per-limb vertical force divided by body weight |
| Medium | Gravity, buoyancy, damping, and friction of the environment |
| Motion report | The animation's pose, phase, anchors, force echo, and proposed directive |
| Onset | The delay after the first loaded tick before the drive starts |
| Physical channel | A channel claimed as contact-impulse physics: horizontal position, horizontal velocity, contact and load |
| Plant | One continuous confirmation of one limb's contact; owns the clock and the impulse counter |
| Pose correction | The bounded pose offset applied after the animation and before the display residual |
| Profile | The designer's per-animation contact rows |
| Remaining | The undelivered net impulse vector of one plant |
| Resolved row | The per-limb blend of the active rows for one contact index |
| Reverse lobe | A negative increment of a row's shape, before the forward lobe |
| Row | See drive row |
| Shape | The authored signed cumulative samples of a row's delivery window |
| Stance window | The binding's contact duration; the fallback delivery window |
| Stop speed | The project speed below which the rest state takes over |
| Support polygon | The convex hull of the loaded sole points on the support plane |
| Transmission | Delivered net over authored net for one plant |
| Transition brake | The body-level one-gravity removal on a no-input or intent-direction-change tick |
| Tuning | The project's material, gravity, medium, tick, and terrain values |
| Windup | The pre-enable phase of a plant; an early close reports `WindupMiss` |
