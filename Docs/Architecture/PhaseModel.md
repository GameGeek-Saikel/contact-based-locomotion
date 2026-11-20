# Phase model

Phase is the shared clock of the contact program, the PCMF, and the predictor. This page defines it; prior documents used "phase" without a domain or ownership rule.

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
| Phase confidence | Predictor/estimator confidence in the proposed phase | Q1.15 |

`phase_epoch` increments on reset, teleport, mode switch, contact-plan replacement, or a phase discontinuity. Phase is **not** a pose-frame index and is **not** a fractional contact weight.

## Ownership and events

| Item | Producer | Consumer | Authority |
|---|---|---|---|
| Contact window/duty | Contact program + morphology profile | PCMF field/planner, predictor | Data |
| Body phase | Phase estimator (kernel contact ticks + stride) | PCMF, predictor | Proposal |
| Limb phase | Body phase + per-limb offset | PCMF, solver | Proposal |
| Plant/release event | Kernel contact confirmation + plan | Predictor, anchors, force gate | Kernel contact is authoritative |
| Phase proposal | PCMF report | Predictor/coupling | Proposal, not veto |
| Phase epoch | Kernel/coupling | All layers | Contract |

A phase proposal cannot veto a valid kernel contact. If the proposal says swing and the kernel has a loaded contact, the kernel keeps the contact, the PCMF reports a mismatch, and the solver follows the contact. If the proposal says support and the kernel has no contact, the proposal is rejected and the anchor is released.

## Contact pattern is discrete

The field may blend poses, but it must not blend contact bits into fractional contact. The field selects a **discrete contact pattern** from a small pattern set (for example: walk, jog, run, turn, strafe-left, strafe-right, stop, stair-up, stair-down), with hysteresis. The pattern defines:

- per-limb contact windows and duty factors;
- phase offsets and support-pattern id;
- swing/stance order and double-support/flight intervals.

Pose blending happens inside the selected pattern; pattern changes are handled by a transition with a contact event and a bounded blend. `c^0 = sum_i w_i c_i` in an earlier draft is replaced by `pattern = select(...)`, then `c = pattern.contact`.

## Estimator and warp

- The phase estimator advances `phi_b` by `dphi` each tick and corrects toward the kernel's confirmed contact ticks: a plant event pulls the limb phase to the window start within a bounded correction; a release event pulls it to the window end.
- `dphi` comes from body speed/stride and the selected pattern; it is clamped to the pattern's valid range.
- Phase warp is monotonic: it may advance or pause phase to align contact, but it may not run backward across a plant/release event. A warp beyond the bound releases the anchor and reports `PhaseConflict`.
- A phase reset increments `phase_epoch` and is treated as a discontinuity by the predictor.

## Conflict resolution

| Kernel contact | PCMF proposal | Result |
|---|---|---|
| Supported/loaded | Support | Normal: anchor, phase, predictor valid |
| Supported/loaded | Swing | Kernel wins; force stays; report mismatch; release phase proposal, not the contact |
| No contact | Support | Proposal rejected; no anchor; predictor falls back; report mismatch |
| Contact transition (plant/release) | Either | Transition state: no predicted propulsion for one tick unless the predictor has a plan-confirmed window; prediction-debt ledger records the difference |
| Unknown/low confidence | Any | Fallback: use actual report; no predicted force |

## Contract fields

The v2 contract carries:

| Field | Meaning |
|---|---|
| `PhaseEpoch` | Monotonic epoch; resets on discontinuity |
| `BodyPhase` | Q0.16 phase in `[0,1)` |
| `LimbPhase[L]` | Per-limb phase |
| `PhaseRate` | Phase/tick |
| `PhaseConfidence[L]` | Proposal confidence |
| `ContactPatternId` | Discrete pattern id |
| `ContactWindowStart[L]`, `ContactWindowEnd[L]` | Window bounds |
| `PlantTick[L]`, `ReleaseTick[L]` | Last event ticks |
| `PhaseFlags` | Conflict/reset/fallback |

## Acceptance

- Phase is in `[0,1)` and advances monotonically within an epoch.
- A plant/release event is observed exactly once and advances the epoch only on reset.
- The contact pattern is discrete; no fractional support is used by the force gate.
- A phase/contact conflict is reported and resolved in favor of kernel contact.
- Predictor phase age and validity are observable; a stale/conflicted phase falls back.
- Same input/contact events/decision record produce the same phase sequence.

## Related documents

- [Contact plan](ContactPlan.md): plan that carries the pattern/windows.
- [Latency](Latency.md): prediction rules using phase age/validity.
- [Contract v2](ContractV2.md): phase fields.
- [Motion adaptation](MotionAdaptation.md): field/pattern selection.
- [Architecture review](ArchitectureReview.md): finding F4.
