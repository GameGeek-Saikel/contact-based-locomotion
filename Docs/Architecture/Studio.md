# Studio

`Tools` is the CBL Parameter Studio: a browser application that analyzes locomotion clips,
authors the per-animation contact rows, bakes and checks the drive bank, and previews the CBL
replay. It is not a runtime; it never writes kernel state.

## Data flow

```text
Start dialog -> Demo/Assets or manual import
  -> asset loader -> LoadedAsset (root, clips, metadata)
  -> auto map -> RigMapping -> sole estimate -> SoleReport
  -> analysis -> AnalysisResult (series, contacts, metrics, warnings)
  -> derive + checks -> AnimationDerived, LoadCheckReport
  -> suggestions (adopted explicitly)
  -> session + TOML export -> LocomotionProfile.toml, ProjectConfig.toml
```

## Modules

| Path | Responsibility |
|---|---|
| `types/` | Shared contracts, units, defaults |
| `core/assets/` | glTF/GLB loading, virtual file map, fingerprint, unit and axis, demo bundle |
| `core/rig/` | Bone-name matching and calibrated sole points |
| `core/analysis/` | Sampling, contact detection, gait, slip, COM, force, jump, warnings |
| `core/generate/` | Sequential clip analysis, contact fit, bucket solve, auto parameters |
| `core/profile/` | Parameter specs, derivation, checks, TOML, shape math |
| `core/simulation/` | Debug CBL replay on a fixed floor |
| `core/runtime/`, `core/world/`, `core/timeline/` | Runtime state, world frame, and timeline layout |
| `core/render/`, `components/viewport/` | Three.js stage, cameras, gizmo, debug overlays, chart |
| `core/debug/` | Contact decals, foot trajectory, drive impulse, body velocity, slip |
| `core/session/` | Versioned session schema, archives, autosave, import/export |
| `state/` | Studio store, playback store, effects, events |
| `workers/` | Off-main-thread analysis jobs |
| `i18n/`, `locales/` | CLIFF resources and the React provider |

## Analysis

Each foot carries two calibrated probes: one on the foot bone for the heel and one on the
toe/ball bone for the forefoot. The analyzer samples on private clones and never touches the
live scene. `both` mode requires both probes inside the tolerance; `any` mode accepts one probe
and a shallow hover band. Slip is the residual sole motion, not a contact condition.

A stance also carries a rigid-motion fit: translation, yaw rate, and the lowest sole point.
`fitPivotSeries` fits one constant velocity over the stance. A flat patch is pinned by its
centroid; a rolling foot by its lowest point. A zero pivot is valid.

One-shot transition clips relax the loop-only balance and friction warnings. A one-shot
in-place clip is not one treadmill, so its slip pass measures against a per-sample ground built
from the loaded feet's pivot velocities.

## Generation

The generator turns the measured pin displacement into one impulse curve per row. Each delivery
window is split into 8, 12, or 16 buckets. A unit impulse in one bucket is a step in the
cumulative shape, so the body response is linear in the bucket impulses. One weighted least
squares solves every bucket of every row against every pin of every contact.

A loop's zero-net closure is an exact constraint; its measured cycle displacement is a soft
target. A one-shot fixes its measured entry speed. The solver runs a constrained candidate whose
suffix sums stay positive and a free candidate that may brake at the end. The selection minimizes
`maxSlip + 0.5 * visibleSlip + 0.25 * spread(perLimbMaxSlip)`.

Generated values are rounded to two decimals; the catalog step is 0.01 N s. They become the
animation's reset defaults. A manual contact or shape edit clears the automatic flag.

## Preview

`core/simulation/drivePreview.ts` replays the authored rows through the CBL plant map on a flat
preview ground. Each plant opens on its analyzed contact, waits for its onset, then delivers its
signed curve share. The holder follows the replay body; the original-animation ghost follows the
measured reference. The clip keeps its authored playback time: impulse changes never change pose
timing.

Seven debug layers are registered: contact projection decal, foot trajectory, foot slip, floor
penetration, drive impulse, body velocity, and the original animation ghost.

## UI

| Area | Content |
|---|---|
| Left panel | Analysis, debug settings, generation |
| Right panel | Character, animation, contact rows, derived values, exports |
| Timeline | Clip list, animation time, contact segments, playhead |
| Viewport | Stage, camera, gizmo, grid, debug overlays, chart |
| Shell | Menus, archives, locale, status, notifications |

## Export

The export tab writes `LocomotionProfile.toml` (`cbl.profile`) and `ProjectConfig.toml`
(`cbl.project`). The session JSON is separate and versioned; it carries the editor state, not
runtime data. The C++ host bakes the drive bank from the two TOML files.

## Verification

```bash
cd Tools
npm ci
npm run typecheck
npm test
npm run build
npm run check:isolation
```

The unit suite has 16 files and 419 passing cases (one skipped). The end-to-end CBL preview test
runs the production bundle against the demo assets.
