# Phase model

Phase is the animation's clock for the contact pattern, the pose field, and the predictor. This page defines the
domain, the discrete pattern and its contact windows, the events and conflicts, and the phase rate.

The pattern, the contact window, the event machinery, the binding-driven rate, and the cadence clamp are part of the
PCMF.

## Domain

| Quantity | Definition | Unit |
|---|---|---|
| Body phase `phi_b` | progress through the current contact cycle, in `[0,1)` | 16-bit fraction, `PhaseEpoch` |
| Limb phase `phi_l` | `frac(phi_b + offset_l)`, with the offset from the pattern | 16-bit fraction |
| Contact window `[plant_l, release_l)` | the phase interval in which limb `l` may be in support; duty `d_l = release_l - plant_l` | phase units |
| Double support, no support | two or more limbs inside their windows; no limb inside its window | state |
| Landing, liftoff | a limb entering or leaving its window this tick | event |
| Phase age | ticks since the epoch or the last reset | ticks |
| `PhaseConfidence` | calibrated probability that the proposal matches the kernel contact | 15-bit fraction |

`PhaseEpoch` increments on a reset, teleport, mode switch, a committed plan change, or a phase discontinuity. A
plan refresh does not increment it, because the support schedule is unchanged. Phase is not a pose-frame index,
not a fractional contact weight.

## Phase rate

The phase advances at `phaseRate = speed / stride`, with `stride` from the baked binding view, clamped by the
binding's cadence limit and reported as `CadenceClamped`. The baked value is authoritative; a pattern's built-in
stride is used only when the view supplies no value.

```text
phaseRate = speed / stride_m        per-tick advance = phaseRate * dt
speed cap = stride_m * cadence_max_hz
```

- `speed` is the achieved horizontal body speed from the kernel, never the intent, a plan sample, or a clip rate.
- The bake fills `stride_m` and `cadence_max_hz` from the field primitive and the bake defaults; no project tuning or profile key supplies them.
- The clamp reports `CadenceClamped` with the animation, the speed, and the cap. Above it the phase cannot track
  the body and the anchors slip. The load check rejects an animation whose operating speed exceeds
  `stride_m * cadence_max_hz`; the clamp then guards transients and a carried entry speed
  ([Drive numbers](DriveNumbers.md)).
- Below the clamp the rate is free: a slow walk plays slowly. At the project stop speed the host selects the rest
  animation and the rate reaches zero. The rate is never negative; a reversal changes the pattern's direction axis,
  not the sign of the rate.

The phase is a proposal. It follows the body and never drives it: an unachieved intent does not advance the
phase, and the kernel contact and the achieved speed are authoritative.

## Patterns

| Axis | Values | Function |
|---|---|---|
| Regime | the animation's pattern regime from the binding | support timing and duty |
| Direction | forward, back, strafe, aim offset | foot placement and torso target |
| Terrain | flat, slope, stair, rough, moving platform | support frame, clearance, foot roll |

The tuple `(regime, direction, terrain)` is the pattern id. The PCMF selects each axis with hysteresis and
asserts only combinations in the compatibility table of the field asset (`patterns.compatibility`), which is
authoring data, not solver code, and is validated by the field validator. A terrain axis never changes the regime
by itself, and a direction change does not create a new gait. An incompatible tuple falls back in axis order
terrain, then direction, then regime, and sets `PatternIncompatible`; with no compatible tuple it uses
`flat/forward/walk`.

The contact program and the selected pattern are the single producer of the contact window; the field asset
stores windows as annotated data and does not define a live second window. Phase offsets and the swing/stance
order come from the pattern. A pattern change drafts a new plan; a committed change increments `PlanId` and
`PhaseEpoch`, and a refresh keeps both.

## Windows and events

The baked binding view supplies the stance window, the stride, and the cadence limit; the window width is the duty
factor. The committed plan carries `PlantTick` and `ReleaseTick` per limb, and the phase window is the phase image
of that interval. See [Contact plan](ContactPlan.md).

A plant event fires when the kernel confirms load on a sole point: the plant gets its id and the limb clock starts
at zero, so `windup` is measured from that tick. A release event fires when the kernel loses the plant; a planned
plant the kernel does not confirm is a mismatch, not a contact.

A plant event pulls the limb phase to the window start and a release event pulls it to the window end, within a
bounded correction that changes the offset, not the rate. Phase advances monotonically inside an epoch, and a
correction may pause or advance it but never reverse it. A correction beyond the bound releases the anchor and
reports `PhaseConflict`; a reset increments `PhaseEpoch`.

## Conflicts

| Kernel contact | PCMF proposal | Result |
|---|---|---|
| loaded plant | support | normal: anchor, phase, and prediction valid |
| loaded plant | swing | kernel wins; the contact stays, the proposal is released, the mismatch is reported |
| no contact | support | proposal rejected; no anchor; the predictor falls back; the mismatch is reported |
| transition inside the committed plan | either | `PlanConfirmedSpeculative`: bounded pre-contact request, no propulsion before confirmation |
| transition outside the committed plan | either | `UnpredictedTransition`: no predicted contact, a contact hole |

A proposal neither vetoes a valid kernel contact nor creates one; below the confidence gate the predictor falls
back. Contact is decided by the kernel, and the plan and phase only make it predictable.

## Confidence and bootstrap

`PhaseConfidence` is a calibrated probability that the proposed window matches the kernel contact, not a raw
heuristic. It combines the contact-timing residual, anchor agreement, predictor error over the last window, and
pattern fit. Calibration fits a monotone map on a validation set and reports reliability per bin; the estimator
is not trusted until that report exists.

A bootstrap tick, a backend swap, a field swap, and a replay restore start at confidence 0. The null backend
holds the pose and reports `PlanState = NoPlan` with `PhaseConfidence = 0`; the kernel steps on confirmed contact
only, and the turn still completes.

## Contract fields

The report carries `PhaseEpoch`, `BodyPhase`, `LimbPhase[L]`, `PhaseRate`, `PhaseConfidence[L]`, the pattern id,
the window bounds, `PlantTick` and `ReleaseTick`, the applied and proposed plan ids, and `PhaseFlags`; see
[Motion contract](Contract.md).

## Acceptance

- Phase stays in `[0,1)` and advances monotonically inside an epoch.
- The phase rate equals the achieved speed over the baked stride until the clamp, and `CadenceClamped`
  carries the state, speed, and cap.
- A plant or release event is observed once and advances the epoch only on a discontinuity or a committed change.
- A refresh keeps the epoch and releases no anchor; no fractional support reaches the force gate; a phase/contact
  conflict is reported and resolved in favor of the kernel contact.
- Confidence is calibrated, a bootstrap starts at 0, and the null backend runs a full tick with no invented plan.

## Related documents

- [Contact plan](ContactPlan.md): the plan that carries the plant and release ticks.
- [Latency](Latency.md): the prediction that consumes the phase and its confidence.
- [Drive model](DriveModel.md): the impulse model the achieved speed comes from.
- [Drive numbers](DriveNumbers.md): stride and cadence headroom.
- [Motion contract](Contract.md): phase, plan, and anchor fields.
- [Project config](../Reference/ProjectConfig.md): character, world, analysis, and the animation/part binding.
- [Motion adaptation](MotionAdaptation.md): the field that selects the pattern and proposes the phase.
