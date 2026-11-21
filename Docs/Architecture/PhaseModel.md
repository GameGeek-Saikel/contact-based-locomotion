# Phase model

Phase is the shared clock of the contact program, the PCMF, and the predictor. The model below defines the domain, ownership, and events.

## Definitions

| Quantity | Definition | Unit/domain |
|---|---|---|
| Body phase `phi_b` | Normalized progress through the current body contact cycle | `[0, 1)`, epoch `phase_epoch` |
| Limb phase `phi_l` | Per-limb offset from the body phase: `phi_l = frac(phi_b + offset_l)` | `[0, 1)` |
| Phase rate `dphi` | Phase advance per tick, from body speed/stride or authored cycle | 1/tick |
| Contact window `[plant_l, release_l)` | The phase interval in which limb `l` is allowed to be in support | phase units |
| Duty factor `d_l` | Window width `release_l - plant_l` | dimensionless |
| Double support | Two or more limbs inside their contact windows | state |
| Flight | No limb inside its contact window | state |
| Landing | A limb entering its contact window this tick | event |
| Liftoff | A limb leaving its contact window this tick | event |
| Phase age | Ticks since the last phase epoch/reset | ticks |
| Phase confidence | Predictor/estimator confidence in the proposed phase | 15-bit fraction |

`phase_epoch` increments on reset, teleport, mode switch, a committed contact-plan change, or a phase discontinuity. A plan refresh does not increment it: refresh keeps `PlanId`, support schedule, and epoch, so the predictor sees the same phase/plan state. Phase is **not** a pose-frame index and is **not** a fractional contact weight.

## Ownership and events

| Item | Producer | Consumer | Authority |
|---|---|---|---|
| Contact window/duty | Contact program + morphology profile | PCMF field/planner, predictor | Data |
| Body phase | Phase estimator (kernel contact ticks + stride) | PCMF, predictor | Proposal |
| Limb phase | Body phase + per-limb offset | PCMF, solver | Proposal |
| Plant/release event | Kernel contact confirmation + plan | Predictor, anchors, force gate | Kernel contact is authoritative |
| Phase proposal | PCMF report | Predictor/coupling | Proposal, not veto |
| Phase epoch | Kernel/coupling | All layers | Contract; committed plan change only |
| Applied/proposed plan id | Kernel query / PCMF report | Predictor, replay | Contract |

A phase proposal cannot veto a valid kernel contact. If the proposal says swing and the kernel has a loaded contact, the kernel keeps the contact, the PCMF reports a mismatch, and the solver follows the contact. If the proposal says support and the kernel has no contact, the proposal is rejected and the anchor is released.

The phase owner does not commit plans. A `PlanDraft` is a contact-plan proposal; only a `CommittedPlan` changes `PhaseEpoch`. A refresh of the committed plan leaves both the phase epoch and phase age untouched. See [Contact plan](ContactPlan.md).

## Contact pattern is discrete

The field may blend poses, but it must not blend contact bits into fractional contact. A pattern is composed from three axes, not one mixed list:

| Axis | Values | Function |
|---|---|---|
| Contact regime | walk, jog, run, turn, stop, flight, land | Sets support timing and duty |
| Direction/aim | forward, back, strafe-left/right, aim offset | Sets foot placement and torso target |
| Terrain adaptation | flat, slope, stair, rough, moving platform | Sets support frame, clearance, and foot roll |

The discrete pattern id is the tuple `(regime, direction, terrain)`. The PCMF selects each axis with hysteresis and then asserts only combinations in the declared compatibility table; an incompatible tuple falls back to the nearest compatible tuple and sets `PatternIncompatible`. A terrain axis never changes the contact regime by itself, and a direction change does not create a new gait. The compatibility table lives in the field asset (`patterns.compatibility`) as authoring data, not in solver code, and is validated by the field validator.

The initial allowed set is the Cartesian product of `{walk, jog, run, stop}` x `{forward, back, strafe-left, strafe-right}` x `{flat, slope, stair}`, plus `{turn}` x `{forward, aim-left, aim-right}` x `{flat, slope}`, plus `{flight, land}` x `{forward}` x `{flat}`. A missing tuple falls back in axis order terrain, then direction, then regime, so a slope walk can fall back to a flat walk before it falls back to a slope jog. If no compatible tuple exists, it uses `flat/forward/walk` and sets `PatternIncompatible`. The fallback keeps hysteresis per axis and never changes the contact window producer.

The contact program plus the selected pattern is the **single producer** of the contact window. The field asset stores windows as annotated data, but it does not define a second live window; the query/report carry `ContactWindowStart/End` from that one producer. Phase offsets and swing/stance order come from the pattern, not from a separate gait table.

Pose blending happens inside the selected pattern; pattern changes are handled by a transition with a contact event and a bounded blend. A pattern change drafts a new plan; it increments `PlanId` and `PhaseEpoch` only if the new plan is committed with a changed support schedule. `c^0 = sum_i w_i c_i` in an earlier draft is replaced by `pattern = compose(...)`, then `c = pattern.contact`.

## Estimator and warp

- The phase estimator advances `phi_b` by `dphi` each tick and corrects toward the kernel's confirmed contact ticks: a plant event pulls the limb phase to the window start within a bounded correction; a release event pulls it to the window end.
- `dphi` comes from body speed/stride and the selected pattern; it is clamped to the pattern's valid range.
- Phase warp is monotonic: it may advance or pause phase to align contact, but it may not run backward across a plant/release event. A warp beyond the bound releases the anchor and reports `PhaseConflict`.
- A phase reset increments `phase_epoch` and is treated as a discontinuity by the predictor.

## Confidence and bootstrap

`PhaseConfidence` is a calibrated probability that the proposed phase window matches the kernel's confirmed contact, not a raw heuristic. The estimator combines the contact-timing residual, the anchor/contact agreement, the predictor error over the last window, and the pattern-fit score. Calibration fits a monotone map on a validation set and reports reliability by confidence bin; the estimator is not trusted until that report exists.

The predictor requires `PhaseConfidence >= c_min` (default 0.6, profile-declared). Below the threshold it uses the last actual phase and forces predictor fallback. A bootstrap tick, a backend swap, a field swap, and a replay restore start with confidence 0 until contact evidence exists; they do not inherit a high confidence.

The null/pose-hold backend produces a held pose with no plan source and a report that sets `PlanState = NoPlan` and `PhaseConfidence = 0`. The kernel then uses only confirmed contact and produces no predicted force; the turn still completes. This is the explicit no-plan fallback, not an invented plan. The bootstrap report carries the reason (`Bootstrap`, `NoPlan`, `FieldSwap`, `ReplayRestore`) and is recorded for replay.

## Conflict resolution

| Kernel contact | PCMF proposal | Result |
|---|---|---|
| Supported/loaded | Support | Normal: anchor, phase, predictor valid |
| Supported/loaded | Swing | Kernel wins; force stays; report mismatch; release phase proposal, not the contact |
| No contact | Support | Proposal rejected; no anchor; predictor falls back; report mismatch |
| Contact transition (plant/release) | Either | `PlanConfirmedSpeculative`: bounded normal pre-contact ramp from the committed plan, no propulsion before confirmation; `UnpredictedTransition`: no predicted force and a contact hole. Prediction-debt ledger records the difference |
| Unknown/low confidence | Any | Fallback: use actual report; no predicted force |

## Contract fields

The motion contract carries:

| Field | Meaning |
|---|---|
| `PhaseEpoch` | Monotonic epoch; resets on discontinuity |
| `BodyPhase` | 16-bit fraction phase in `[0,1)` |
| `LimbPhase[L]` | Per-limb phase |
| `PhaseRate` | Phase/tick |
| `PhaseConfidence[L]`, `ConfidenceSource` | Calibrated proposal confidence and its source |
| `ContactPatternId` | Discrete pattern id |
| `ContactWindowStart[L]`, `ContactWindowEnd[L]` | Window bounds |
| `PlantTick[L]`, `ReleaseTick[L]` | Last event ticks |
| `AppliedPlanId`, `ProposedPlanId` | Committed plan in force and draft for the next tick |
| `PhaseFlags` | Conflict/reset/fallback |

## Acceptance

- Phase is in `[0,1)` and advances monotonically within an epoch.
- A plant/release event is observed exactly once and advances the epoch only on a phase discontinuity or a committed plan change.
- A plan refresh does not increment `PhaseEpoch`, release anchors, or trigger predictor fallback.
- The contact pattern is discrete; no fractional support is used by the force gate.
- A phase/contact conflict is reported and resolved in favor of kernel contact.
- Predictor phase age and validity are observable; a stale/conflicted phase falls back.
- Contact holes are reported with rate, impulse, and duration; the zero-age claim is limited to steady support.
- Pattern axes compose, incompatible tuples fall back, and the contact window has one producer.
- Phase confidence is calibrated, a bootstrap starts at 0, and the null backend drives a full tick with no invented plan.
- Same input/contact events/decision record produce the same phase sequence.

## Related documents

- [Contact plan](ContactPlan.md): plan that carries the pattern/windows.
- [Latency](Latency.md): prediction rules using phase age/validity.
- [Motion contract](Contract.md): phase fields.
- [Motion adaptation](MotionAdaptation.md): field/pattern selection.
