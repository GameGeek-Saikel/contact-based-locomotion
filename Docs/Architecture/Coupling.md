# Coupling

The coupling layer connects the kernel and animation runtime. It owns the typed contract, the fixed tick schedule, the one-tick latch, the authority mode, and residual accounting.

It is the third logical layer and a CBL contribution. The contract types live in `Cbl/Core/Coupling` because they are part of the kernel's stable C ABI, but the layer is not a kernel subsystem: it defines the boundary and is tested as a separate contract. The runtime bridge is in `Bridge/`. It writes neither body displacement nor pose; it can request a pose offset, release anchors, or clamp a residual.

The one-tick latch described below is the current implementation, not a permanent invariant. The target predictor-corrector schedule is in [Latency](Latency.md).

## Contract

The contract has a semantic shape and a quantized transport form. `Cbl/Core/Coupling/Contract.h` defines the transport types. The bridge converts axis order, space, and quanta.

### Downlink query

`MotionQuery` carries:

| Field | Content |
|---|---|
| `Tick`, `DeltaMicroseconds` | Tick identity and step duration |
| `Position`, `Velocity`, `Facing`, `YawRate` | Body state after the kernel solve |
| `Mode`, `Flags` | Authority mode and query flags |
| `Trajectory[MaxTrajectorySamples]` | Six world samples at 0.2 to 1.2 s |
| `Supports[MaxSupportPlanes]`, `SupportCount` | Support planes with point, normal, surface velocity, friction, and channel |
| `Environment[MaxEnvironmentProxies]`, `EnvironmentCount` | 2D footprints with vertical range and confidence |
| `RequiredClipTags`, `ExcludedClipTags`, `MaxCandidateFrameOffset` | Host candidate overrides |
| `Gravity`, `TimeScale` | Gravity and animation time scale |

The host tag overrides replace the runtime Walk rules for that query. `MotionQueryFlagLockSelection` lets a query skip periodic search while its candidate tags still match. A phase change must use `RequestSearch` or `CancelTransition` with a forced switch.

### Uplink report

`MotionReport` carries:

| Field | Content |
|---|---|
| `Channels[MaxCouplingChannels]`, `ChannelCount` | Per-foot phase, lock phase, release reason, anchor, planted point, normal, ground offset, blend, and slip ratio |
| `RootDelta` | Root displacement in character-local space, in meters |
| `DistanceDelta` | Distance-curve advance along character forward, in meters |
| `RootDeltaYaw` | Root yaw increment for this tick, in radians |
| `RootBoneYawOffset` | Root-bone yaw relative to the bind-pose root, in `[-π, π]` |
| `BalanceProjection` | Balance reference point |
| `MinFootHeight` | Lowest foot height |
| `FootSlipRatio` | Support-foot slip **rate** divided by body horizontal speed; a speed diagnostic, not the absolute anchor distance. The required absolute gate is specified in [Foot slip metric](SlipMetric.md). |
| `QualityFlags`, `DeltaSource` | Animation quality bits and displacement source |

Three quantities are easy to confuse:

| Field | Meaning | Use |
|---|---|---|
| `RootDelta` / `RootDeltaYaw` | Animation root displacement and yaw increment for this tick | Root ledger and root-motion hosts |
| `RootBoneYawOffset` | Yaw of the root bone relative to the bind pose, not an increment | Feeds `AnimGaitState::RootBoneDelta` for the 50-degree standing-turn test |
| `FootSlipRatio` | Support-foot anchor slip **rate** divided by body horizontal speed; zero means fully locked. This is a speed diagnostic, not the absolute slip distance. The required health gate uses the contact-point distance from the initial support anchor; the demo's current per-leg force cut still uses the rate, which is an identified defect. See [Foot slip metric](SlipMetric.md). | Speed diagnostic |

Do not fill `RootBoneDelta` from `RootDeltaYaw`. A 50-degree per-tick value at 60 Hz is 3000 degrees per second, so the turn threshold never triggers.

`MotionLedger` carries `Mode`, `ModeTicks`, `RootResidual`, `RootResidualYaw`, `ResidualDecay`, `MaxResidual`, and `Flags`.

### Quantized transport

Position uses 1/4096 m, speed uses 1/65536 m/s, angle uses 1/65536 rad, direction uses Q0.15, and ratios use Q1.15. Facing is a unit vector, so the kernel does not evaluate trigonometry for it. `Bridge/MotionCoupling.*` performs the conversion.

## Displacement source

`DeltaSource` selects how the report reconciles with body motion.

| Source | Field | Meaning |
|---|---|---|
| `RootMotion` | `RootDelta` | The clip extracts root motion. The ledger reconciles the full 3D delta. |
| `DistanceCurve` | `DistanceDelta` | The clip is in place. Distance matching advances it. The ledger reconciles horizontal motion only. |

Using `RootDelta` on an in-place clip treats the body's own displacement as residual, so the pose offset saturates. The reference demo uses in-place Walk and Jog clips and therefore uses `DistanceCurve`. `--rm` assets use `RootMotion`.

## Timeline

Current latched schedule:

```text
tick N
  Kernel.Step uses contact snapshot N-1 and served report N-1
  Animation.Tick produces MotionReport N
  Coupling.Latch(MotionReport N)
  Coupling.Reconcile(MotionQuery N, MotionReport N)

tick N+1
  Kernel uses MotionReport N
```

The target replaces the served report with a predicted current-tick report and corrects against the actual report; see [Latency](Latency.md).

| Data | Latency |
|---|---|
| `MotionReport` | 1 tick |
| `HeightRequest` | 1 tick |
| Contact snapshot | 1 tick |
| `MotionQuery` | 0 ticks |

The first tick has no report. A stale report releases anchors, and the kernel uses its own contact data.

## Scheduler

`CouplingScheduler` in `Cbl/Core/Coupling/Scheduler.h` is the only execution point. It runs three steps per tick.

| Step | Call | Semantics |
|---|---|---|
| 1 | `Serve()` | Returns the most recent latched report. The solve runs before animation, so tick N reads the report from tick N-1. The first tick returns zero. |
| 2 | `Latch(report N)` | Publishes report N to tick N+1. |
| 3 | `Reconcile(query N, report N, config)` | Applies mode hysteresis, root residual, pose offset, and height request. |

Reconciliation:

```text
kernelDelta    = query.Position - previousQuery.Position
animDeltaWorld = R(facing) * (report.DeltaSource == RootMotion ? report.RootDelta : report.DistanceDelta)
residual       = clampLength(animDeltaWorld - kernelDelta, MaxResidual)
```

For `DistanceCurve`, the vertical component is zero.

| Mode | Pose offset |
|---|---|
| `Kernel` / `Decoupled` | `PoseOffset = residual` |
| `Blended` | Low-pass to `residual * gain`; the host converts the decay factor from `2^(-dt/halfLife)` to Q1.15 |
| `Coupled` | No pose offset; set `CoupledRequest` |

A clipped residual, stale report, teleport, rollback, or mode switch sets `ReleaseFootLocks`. The host clears foot anchors and transitions on that event. A teleport or rollback report belongs to the old position and does not participate in reconciliation; the position baseline is reseeded from the post-teleport query.

## Height request

The scheduler takes the equal-weight height of confirmed support planes:

```text
supportHeight = mean(plane.PointZ)                      // Confirmed planes only
bodyBottom    = query.PositionZ - ProxyHalfHeight
delta         = clamp(supportHeight + ProxyOffset - bodyBottom, -MaxDropHeight, +MaxStepHeight) * HeightRatePerTick
```

The events are `ModeSwitched`, `ResidualClamped`, `ReleaseFootLocks`, `CoupledRequest`, `HeightClamped`, `LedgerReset`, `StaleReport`, and `NoSupport`. `MotionLedger::Flags` contains current-tick events only, not cumulative history.

The reference demo resolves body height through the containment sweep. `CouplingScheduler` still produces `HeightRequest`, visible with `--trace-coupling`, but the demo does not apply it a second time: applying it on top of the same support geometry fights the sweep. Hosts without a containment sweep can apply the request after their sweep.

## Surface velocity

`DemoProbePosition::SurfaceVelocity` and `ContactCold::SurfaceVelocity` use the same meaning: the reverse of the foot's velocity relative to the body. The host writes it into the contact snapshot, and the kernel applies it to that probe's contact during the step.

A stance foot moves backward relative to the body. Passing that motion to the kernel makes friction act on the real foot-to-ground slip instead of treating the body as sliding on a static floor. A moving platform uses the same field. A swing foot has no stance phase, so it uses a static ground surface.

## Authority modes

| Mode | Body displacement | Animation root motion |
|---|---|---|
| `Kernel` | Kernel | Pose offset |
| `Blended` | Kernel | Bounded pose offset and small velocity requests |
| `Coupled` | Kernel decides | Root motion request |
| `Decoupled` | Kernel | Pose offset |

The default mode is `Blended`. Mode switches use hysteresis, and a switch tick writes one mode.

## Degradation

| Case | Behavior |
|---|---|
| Empty animation assets | Procedural pose; kernel keeps full authority; set the fallback flag |
| Empty candidate set | Keep the current clip; lower the quality flags |
| Budget exceeded | Lower search rate or LOD; keep the physics step |
| Out-of-range data | Keep the last valid value; clear foot locks; set quality flags |
| Teleport or rollback | Clear ledger, foot locks, and transitions; latch again |
| Network correction | Kernel mode; release anchors; blend back |

## Implementation

| File | Role |
|---|---|
| `Cbl/Core/Coupling/Contract.h` | Quantized `MotionQuery`, `MotionReport`, `MotionLedger`, and `HeightRequest`; layout is frozen |
| `Cbl/Core/Coupling/Scheduler.h` | `CouplingScheduler`: latch, reconciliation, mode hysteresis, height request |
| `Cbl/Core/Coupling/Coupling.h` | `AnimGaitState`, `CouplingLatch`, `PoseOffsetLedger` |
| `Cbl/Core/Coupling/FootSlip.h` | Foot-slip ratio |
| `Bridge/MotionCoupling.*` | Kernel query to animation query, animation report to kernel report, pose adjustment to the root bone, and `MotionReport` projection to `AnimGaitState` |

Tests cover contract layout, the one-tick latch, bounded residual in `Blended` mode, height clamping, mode hysteresis, anchor release, and replay. See [Frame pipeline](FramePipeline.md) for stage order.
