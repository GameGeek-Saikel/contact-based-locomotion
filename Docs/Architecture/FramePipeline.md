# Frame pipeline

## Stage order

```text
render frame
  input sample
  fixed tick loop
    tick N
      1. Input          -> MotionIntent + traction request
      2. Steering       -> state intent with world direction and turn rate
      3. Authority      -> AuthorityGrant arbitration
      4. Contact program-> support policy, force/impulse plan
      5. Predict        -> report/plan N* from N-1/state N-1/phase+plan epoch
                           validate: phase window, anchor, confidence,
                           impulse cap
      6. Kernel.Step    -> state N: horizontal/contact state, accounted height/facing
      7. Query v2       -> state N, reachable trajectory, force/contact,
                           supports, environment, phase/plan, aim
      8. PCMF           -> pattern select -> field weights -> base pose
                           -> contact plan -> contact solve -> pose N
      9. Report v2      -> phase proposal, plan, anchors, travel, slip, quality
     10. Coupling       -> correct N* against N; bounded pose offset; debt ledger
     11. Snapshot       -> shape and contact snapshot N
  render interpolation of final pose N-1 and N
```

Input produces intent and a traction request. It never writes body state. The authority grant sets what the character may attempt; the contact program turns it into a support/force plan. The kernel writes horizontal/contact state and the accounted height/facing/collision channels. The PCMF writes pose, a phase proposal, a contact plan, anchors, and the report. The coupling layer predicts/validates/corrects and never becomes a second body writer.

This is the only normative tick sequence. The `Overview`, `Latency`, and paper use the same order; any other sequence is a baseline/example. See [Claim boundary](ClaimBoundary.md), [Phase model](PhaseModel.md), and [Contact plan](ContactPlan.md).

## Frequencies

| Stage | Frequency |
|---|---|
| Input sampling | Event-driven |
| Intent and authority | Physics tick |
| Kernel step | Physics tick, 60 Hz by default |
| PCMF evaluation | Physics tick; LOD may lower distant pose/contact rates |
| Contact solve | Physics tick for near characters; LOD may reduce swing probes |
| Render | Variable rate, interpolated |

There is no per-character database search. The field weights are O(K) and the pose decode is O(Jd); the kernel stays at 60 Hz for all characters.

## Latency

| Data | Produced | Applied |
|---|---|---|
| `MotionReportV2 N*` (predicted) | Coupling, tick N | Kernel, tick N |
| `ContactPlan N*` (predicted) | Coupling/PCMF, tick N | Kernel, tick N |
| `PhaseEpoch`/pattern | Coupling/PCMF, tick N | Kernel/PCMF, tick N |
| `MotionReportV2 N` (actual) | PCMF, tick N | Correction and next prediction |
| `MotionQueryV2` | Kernel, tick N | PCMF, tick N |
| Contact snapshot | Kernel, tick N | Kernel, tick N (current-tick probes; no stale latch) |
| Final pose N | PCMF, tick N | Render, tick N |

The first tick, teleport, rollback, mode switch, stale report, phase/plan change, or contact transition uses the last actual report and releases anchors. A support channel is predicted only when plan, phase window, anchor, and confidence are valid; predicted normal/tangential impulse is capped. Contact transitions that are not predicted are reported as one-tick holes. The predicted path is the normal path; the latch is a fallback. See [Latency](Latency.md).

## Rendering interpolation

A host that renders faster than the tick rate must:

- interpolate position, facing, and skeleton pose between final pose N-1 and N;
- smooth the camera on render frames;
- fire animation events on ticks;
- read gameplay state from the tick snapshot.

The reference demo may render the latest tick pose for deterministic replay; that is a host choice, not a contract requirement.

## Replay

Kernel replay frames store the tick, input, and state hash. PCMF replay restores the field phase/weights, pose history, transitions, anchors, force-response state, and the correction ledger. A replay of the same input/field must produce the same pose and report.

## Reference demo

The reference demo currently runs Motion Matching plus foot lock/display grounding to keep the kernel playable. That pipeline is a comparison baseline, not the target. The target pipeline above is the PCMF; its field, solve, and report replace the search/lock/grounding stages.

## Surface velocity

A stance foot moves backward relative to the body. The host writes `ContactCold::SurfaceVelocity` for each stance probe as the reverse of that relative velocity. The kernel then applies friction to the real foot-to-ground slip. When the foot matches the stride, friction is zero; when the body moves faster than the stride, friction pulls the speed difference back within the friction cone. A moving platform uses the same field. A swing foot uses a static surface.

## Degradation order

| Order | Degradation |
|---|---|
| 1 | PCMF LOD: field top-k, pose rate, swing-probe count |
| 2 | Distant-character contact/IK detail |
| 3 | Shared/held pose at distance |
| 4 | Field update rate |

Physics steps and near-character contact solve keep their fixed rate. Degradation changes pose/contact quality, never kernel authority or displacement.

For the kernel solve, see [Kernel](Kernel.md). For the contract and corrections, see [Coupling](Coupling.md). For the PCMF, see [Motion adaptation](MotionAdaptation.md). For the predictor, see [Latency](Latency.md).
