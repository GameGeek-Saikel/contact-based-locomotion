# CBL Parameter Studio - engineering contract

The studio analyzes locomotion animation and authors CBL locomotion profiles. Its artifact is the
CBL profile file (`format = "cbl.profile"`): a character block, per-animation contact rows, and an
optional procedural external force bank. The tool also keeps a versioned session JSON for
round trips. The only parent-repository input is the optional `Demo/Assets` UAL bundle; a missing
directory falls back to manual import.

## 1. Data flow

```text
StartDialog -> Demo/Assets (optional) -> core/assets/demoAssets -> UAL1 root + merged UAL2/Expanded clips
           (26-clip demo set: Idle, Walk 8, Jog 8, Turn 4, Jog Lean 2, Jog Enter 3; the four turn clips
            are replaced by their _RM source so the preview carries the body yaw)
File[] -> core/assets/loader -> LoadedAsset (root, clips, meta)
       -> core/rig/autoMap -> RigMapping
       -> core/rig/sole -> SoleReport
       -> assetRuntime.replace, playbackController.attach
       -> core/analysis/analyzeClip -> AnalysisResult (series, contacts, metrics, warnings)
       -> core/profile/derive + checks -> AnimationDerived, LoadCheckReport
       -> core/profile/suggestions -> Suggestion[] (adopted explicitly)
       -> core/session + core/profile/toml -> .toml profile, .json session
```

Two stores carry state. `state/studioStore.ts` holds everything persisted and structural.
`state/playbackStore.ts` holds the per-frame time and playing flag. Three.js objects never enter a
store: `core/runtime/assetRuntime.ts` owns the live asset, `core/animation/playbackController.ts`
owns the mixer and the character holder group.

## 2. Module map

| Path | Responsibility |
|---|---|
| `types/` | Shared type contracts and defaults. Read-only for feature agents. |
| `lib/` | Formatting and small pure helpers. |
| `state/studioStore.ts` | Persisted store and every user action. |
| `state/playbackStore.ts` | Per-frame playback state; calls the controller. |
| `state/effects.ts` | Boot restore, analysis scheduling, controller sync, autosave. |
| `state/events.ts` | Viewport command events (`camera:reset`, `camera:fit`, `camera:reset-angle`, `camera:reset-distance`). |
| `core/runtime/` | Live asset registry and bone catalog. |
| `core/animation/` | Playback controller, clip role inference, clip choice. |
| `core/assets/` | FBX/glTF/GLB loading, virtual file system, fingerprint, unit and axis, demo UAL bundle, clip catalog, and supplemental animation associations. |
| `core/world/` | Studio Z-up frame constants and the one rotation from glTF's Y-up frame. |
| `core/rig/` | Bone name matching and sole point estimation. |
| `core/analysis/` | Sampling, contact detection, gait, slip, COM, force, jump, metrics. |
| `core/render/` + `components/viewport/` | Three.js stage, perspective and orthographic cameras, navigation gizmo, viewport runtime, debug preview geometry, preview states, and the floating analysis chart. |
| `core/debug/` | Pure debug preview data: initial contact placement, foot trajectory sampling, and drive impulse resolution. |
| `core/profile/` | Profile defaults, clip-to-animation factory, derivation, design checks, TOML, catalog. |
| `core/generate/` | Sequential clip analysis, per-keyframe slip inverse, and automatic contact-row calculation. |
| `core/simulation/` | Debug CBL replay of the authored rows on a fixed flat floor; the character follows the replay, the ghost the measured reference, and there is no stop or reverse input. |
| `core/settings/` | Debug panel field specs. |
| `core/session/` | Session schema (zod), named archive storage, autosave, download/copy/read helpers. |
| `components/common/` | Shared controls. |
| `components/shell/StartDialog.tsx` | First-run choice: demo bundle or manual import. |
| `i18n/` + `locales/` | CLIFF 1.1 resources, the runtime, the React provider, and the locale switcher. |
| `components/shell/MenuBar.tsx` | File, asset, window, and help menus, with the locale switcher at the right edge. |
| `components/shell/ArchiveMenu.tsx` | Header archive name and the archive manager dialog. |
| `components/shell/HelpDialog.tsx` | Offline shortcuts, guide, and about dialog. |
| `components/debug-panel/` | Left panel. |
| `components/parameter-panel/` | Right panel. |
| `components/timeline/` | Bottom timeline and playback controls. |
| `scripts/` | Isolation check, standalone build, release zip, screenshot capture. |

## 3. Key contracts

### 3.1 Units and world frame

Every number in the store, the analysis, and the profile is SI: meters, seconds, kilograms,
newtons, N·s. Yaw is radians internally and degrees only in fields named `...DegS`. UI strings add
the unit; never store a display unit.

The studio world is Z-up with +X forward, +Y right, and +Z up, following the Unreal-style
left-handed host convention. The WebGL scene graph remains three.js right-handed. `core/world/frame.ts`
owns the constants and the one rotation from glTF's Y-up frame; the loader applies it to the asset
wrapper and everything downstream (bounds, ground, analysis, camera) reads studio
coordinates. The profile stores forward, right, up, so exports need no axis conversion.

### 3.2 Studio store

`useStudioStore` exposes immutable state plus actions. Read state with selectors:

```ts
const analysis = useStudioStore((state) => state.analysis);
const updateParam = useStudioStore((state) => state.updateProfileParam);
```

Relevant slices: `asset`, `clip`, `analysis`, `rig`, `settings`, `tuning`, `preview`, `playback`,
`design`, `profile`, `ui`, `logs`, `notices`, `persistence`, `exportInfo`, `archive`. `generateSelection` holds the clip names checked in the generate tab, and `generation` carries its run status and progress. `ui.debugPreviews`
records each enabled debug preview and `ui.debugBarExpanded` controls the bottom-right dock; neither
is persisted. `asset.associations`
lists the supplemental animation packs currently merged onto the primary asset. Actions that
edit model values return `ActionResult` (`{ ok, message? }`) so the UI can show the reason a value
was rejected. Parameter edits go through `updateProfileParam(specId, context, value)`; the specs and
per-animation/foot expansion come from `core/profile/params.ts`.

### 3.3 Playback

`playbackController` owns time, the mixer, loop modes, and root-motion display. It also keeps an
unwrapped time for the fixed-ground preview and a world XY preview offset that the CBL replay body
drives; the original-animation ghost keeps the measured reference. `playbackStore` mirrors the
current time for the UI. The viewport render loop is the only
place that calls `playbackController.update(dt)` and `usePlaybackStore.getState().syncFrame()`.
Widgets call the `playbackStore` actions (`play`, `pause`, `seek`, `stepFrames`, ...).

### 3.4 Runtime bridge

`assetRuntime.replace(asset)` retires the previous root. The viewport removes the retired root from
the scene and then calls `assetRuntime.disposeRetired()`; nothing else may dispose asset resources.
Committing and attaching the asset, the mapping, and the sole report happens in
`core/assets/importFlow.ts`; feature code must not repeat that sequence.

### 3.5 Analysis

`core/analysis/api.ts` defines `AnalyzeInput` and `AnalyzeClip`. `core/analysis/runner.ts` builds the
input from the store, owns debounce, cancellation, and request ids, and is triggered only by
`state/effects.ts`. The analyzer clones the asset (`SkeletonUtils.clone`), samples on its own private
mixer, and must never mutate the live scene, dispose shared geometry or materials, or touch the
store.

Contact is one standard everywhere: each foot carries two calibrated local probes, one on the foot
bone for the heel and one on the toe/ball bone for the forefoot. Each frame transforms both local
points by their bones and compares their heights with the fixed ground. "both" mode requires both
probes inside the tolerance for a force-bearing plant. "any" mode accepts either probe, and may
also confirm a shallow hover (probe above the tolerance but at most 10 mm up, with the lowest
visible sole within the tolerance band) from the sole point cloud. The sole is never used outside
that band, so a deep swing artifact cannot open a plant. The penetration metric uses the lowest
visible sole vertex when it is deeper than the probe. Sole points are selected per foot and
exclude vertices driven by the opposite foot, so heights, decals, and the support polygon never
borrow the other foot. Rolling or sliding is slip, never a contact condition. Each stance also
carries a rotation-aware kinematic fit: the foot's rigid motion is split into a translation and a
yaw about the vertical axis. A flat patch is pinned by its centroid translation, so a foot that
twists in place reports no translation; a rolling foot is pinned by its lowest point, which is the
only point on the floor. `fitPivotSeries` fits one robust constant velocity over the stance and the
contact records `yawRateRadS` and `yawRad`. A heel or toe probe is never the pin on its own: a
single probe arcs with the foot's yaw. A zero pivot is a valid plant, not a failed fit, so a pure
pivot never falls back to a probe. The foot yaw is reported in the analysis readouts and an advisory
`contact-yaw` warning; it is a rotation, not a linear displacement, so no contact impulse can remove
it. One-shot transition clips
(Jog_Fwd_Enter and the four turns) relax the loop-only balance and friction warnings and drop isolated
contact blips shorter than 50 ms. A one-shot in-place clip is not one treadmill, so its slip pass measures
against a per-sample ground built from the loaded feet's pivot velocities (averaged in double support, held
through flight); an accelerating start then reports its real sole error instead of the single floor it must
pass through. A loop keeps one shared ground. The support polygon uses confirmed contacts only, and the ground plane is
the fixed world Z = 0 established by the loader's bind-pose normalization. After the stable run,
the boundary pass trims a below-floor swing descent and a deep-penetration rebound from touchdown,
and a near-floor lift rebound below the contact median from lift-off. A fast foot can cross the
floor before it plants, so the deepest swing frame is not the touchdown; this pass keeps mirrored
clips such as Jog_Left and Jog_Right on the same stance window. A second boundary check reads
the sole's horizontal speed: a fast contact (median sole speed at least 3 m/s) whose leading
frame's slowest sole point travels below half the run's median is still the swing landing, so
`trimLandingSkid` advances the start by that source frame. Height cannot see it; one 30 fps
frame of a 5 m/s jog is 17 cm of sole travel that no contact row can pin as a plant. Both boundary
rules are geometric and direction-agnostic: Jog_Fwd keeps its first stable frame because its
sole already matches the run, while Jog_Bwd trims its skid frame because it does not. The timeline reads the same contact flags. Analysis warnings are written to the run log with
per-severity counts; the analysis tab shows no warning group, and its confidence row opens the log.
`groundVelocity` is the pin-cluster floor; `groundVelocityRefined` is set when the slide-minimizing
probe search rewrote it, and the generator reuses that vector instead of solving a second floor.

### 3.6 Profile math

`core/profile/derive.ts` is the single implementation of the discrete drive map, the delivery
window, the per-tick contact-force envelope, mean drive force, the row's `friction`, phase rate,
power draw, and turn radius. `core/profile/shape.ts` owns the signed delivery shape: the per-tick
drive share is `impulse * (G(u_k) - G(u_{k-1}))`, so a row with a reverse lobe gives impulse back
before it pushes, and its net is `shape[L - 1] * impulse` once the positive increments are
normalized to one. Every tick delivers drive only, and the body speed is the integral of the net
drive impulse; a steady loop therefore has a zero-net signed cycle.

`core/profile/checks.ts` owns every design check and evaluates the absolute per-tick drive
envelope, not a signed resultant. `friction` is per contact row; the studio solves the static-foot
impulse, derives the minimum from the analysis demand and the solved envelope on the CBL plant
load, and warns below it. A generated row keeps that actual-load requirement; a hand-edited row has
no load history and falls back to the nominal single-support load. The kernel transition brake is a contract target for the kernel, not a
row value; it is not part of the check or the preview. A loop check sums each row's net; a nonzero
cycle net warns because it adds or removes speed every repeat. A generated row set is the studio's
balanced result and is skipped; a hand-edited row set is checked. A one-shot row keeps its full net
and is skipped, because it has no cycle to balance. Do not re-derive the formulas in components.

### 3.7 Parameter catalog

`PARAM_SPECS` lists every editable parameter with id, unit, range, step, scope, and description.
The right panel renders only the profile-owned groups (`character`, `animation`, `external`).
Each clip is its own animation row: `core/profile/animationForClip.ts` derives the authoring role
from the clip name. `syncAnimationForClip` creates the initial default row when an asset first shows
a clip; timeline switching calls `selectAnimationForClip` and never creates parameters. The
animation ID is the profile key; there is no state or gait intermediate. Each animation also
carries a `defaults` snapshot; row and group resets restore it. Auto-calculation replaces that
snapshot with the generated rows, and the defaults travel in the session JSON but not in the
TOML profile. The panel edits the active animation's contact rows and never edits the animation ID or binding
measures. `friction` is per contact row; the studio computes the minimum from the analysis demand and the
per-tick envelope on the CBL plant load, and warns when the authored value is lower. The export tab holds the manual animation selection; `DERIVED_ROWS` feeds the check
summary and the parameter tab does not duplicate derived values. Design checks are advisory: the
export tab shows a compact footer summary and an on-demand dialog, and never disables the export.

### 3.8 Preview scope

The viewport renders the character, ground, world-origin axis triad, a navigation gizmo, the
camera, and a bottom-right debug preview dock. The main stage has no HUD or legend; debug geometry
is drawn only for the previews checked in the dock. The dock collapses to a vertical list of one colored icon and
name per enabled layer (no check column, or 已关闭 when none) and expands in place to every
registered preview; unchecking every layer hides the debug geometry. The floor stays fixed in world
space.

For an in-place clip, `core/simulation/drivePreview.ts` computes a debug replay of the authored rows
through the CBL plant map on the preview ground (flat, no slope, no friction cone, no power clip, no
external resistance, no kernel transition brake). Each plant opens on its analyzed contact, waits
for its authored onset, then delivers its quantized signed drive; the per-tick share follows the
row's `shape` cumulative, so a row with a reverse lobe goes reverse then forward. The replay has no stop or
reverse input. The holder and the ground follow the replay's integrated body; the
original-animation ghost follows the measured reference body, so a row set that does not reproduce
the clip visibly separates from the reference and accumulates slip. The replay track also supplies
the debug overlays and the chart. The camera follows the holder, and the ground grid recenters on
whole meters so its lattice stays world-locked. The clip keeps its authored playback time: impulse
changes never change pose timing. A loop follows the measured cycle. A stance that wraps the seam is
the share it already delivered before time zero, so it delivers its authored impulse exactly once
per cycle, split across its two fragments. Root-motion playback keeps its authored translation and
a fixed floor. `types/debug.ts` owns the preview catalog. Seven layers are registered:

| Preview | Data | Renderer |
|---|---|---|
| Contact projection decal | Every foot touchdown; the posed foot mesh is projected down onto the ground | `core/render/initialContactDecals.ts`, `core/render/contactFootprintProjection.ts` |
| Foot trajectory | World-space toe binding-point series | `core/render/footTrajectoryOverlay.ts` |
| Foot slip | Residual sole path of the current contact and its accumulated distance | `core/render/slipTrajectoryOverlay.ts` |
| Floor penetration | Pose deeper than the project penetration tolerance | `core/render/penetrationOverlay.ts` |
| Drive impulse | Active contact row and authored impulse | `core/render/impulseOverlay.ts` |
| Body velocity | CBL replay body velocity, or the reference when no replay exists | `core/render/bodyVelocityOverlay.ts` |
| Original animation ghost | Authored clip on a cloned rig | `core/render/originalAnimationGhost.ts` |

The penetration layer renders a stencil prepass that marks the pixels where the visible body is in
front of the floor, then a front-side red clone whose shader skips those pixels and every fragment
shallower than the project penetration tolerance. Sunken parts therefore show through the floor
but stay occluded by the body; culling the far side keeps the red area on the near-facing buried
surface instead of the whole buried volume. The tolerance uniform is updated every frame, so a
settings edit changes the red depth immediately. The foot trajectory reads one fixed toe binding point
instead of the lower of two probes, so heel-to-toe roll cannot kink the curve, and its tube radius stays
thin against the model. The slip layer replays the analysis' minimum-residual rule on the visible sole
with the preview body offset removed, draws the residual in red, and labels the current stance with its
accumulated distance. The slip line is a `Line2` with a screen-space width and depth testing
disabled, so it stays readable at any camera distance and shows through a partly grounded foot.
The impulse layer rotates the character-frame vector by the
analyzed root yaw, anchors every arrow at the model center (root bone), colors it by foot, fans two nearly
parallel arrows apart so both colors stay visible, lets the shaft body length alone encode
the magnitude with a fixed head and width, and labels the shaft with the authored magnitude in N·s.
The body-velocity arrow anchors at the model bounds center, the same anchor as the model-direction
axes, and reads the CBL replay velocity (or the reference when no replay exists), so pausing
playback keeps its length and direction.
The ghost owns a second skeleton and mixer; it copies the live root matrix and plays the same clip at
the authored playback time, so its pose and timing never follow an impulse edit. Its world position
is the measured reference, independent of the rows, so a row set that does not reproduce the clip
separates the ghost from the replay character instead of changing the preview pose. Static overlays
live in world space; the ghost attaches under the character holder. `core/render/debugPreviewOverlay.ts`
feeds all seven from one frame context and returns the world-anchored text labels;
`core/render/debugLabels.ts` projects them after the camera settles and `core/render/debugLabelLayer.ts`
reuses one DOM node per label. The bone overlay skips the ghost subtree, so the authored ghost
skeleton never appears as a second set of bones. Contact decals are true world-space stamps: the
replay offset places the stamp where its foot touched down, and the accumulated replay displacement
between the stamp time and the cursor keeps it there. Only the replay ground-travel track moves a
stamp; the reference moves the ghost, not the decal. Without a replay the preview floor is fixed, so
the analysis pin must not drag the footprint through an in-place clip. Seeking forward, seeking
backward, and pausing are deterministic and never re-stamp at the cursor.

Every triad material depth-tests against the character, so the character occludes the axes instead of the axes drawing
over it. Arrowheads are flat triangles; the vertical one yaws toward the camera to stay readable.
The bottom-left gizmo is DOM over the canvas: it projects the three studio axes with the active
camera, draws positive axes as labelled balls and negative axes as hollow rings, and provides real
buttons. Clicking X, Y, or Z switches to an orthographic front, left, or top view; a normal left drag
then returns to perspective at the same direction and apparent scale so the gesture continues. The
top-right icon buttons restore only the camera angle (R) or only the distance (F), cycle the ground grid cell size with a density icon and a two-level grid (minor cells plus heavier 1 m major lines), and the hamburger menu holds checkable preview options: world axes, model-direction axes, ground grid, orthographic projection, unlit shading, and a Blender-style octahedral bone overlay. The world-axis and grid toggles never hide the bottom-left gizmo, and a top-left label names the clip currently shown in the preview. Analysis results live in the left panel, the timeline, and the floating preview chart below the top-right toolbar. The chart morphs from one icon button into a panel and pages through speed, acceleration, foot height, and friction; each page draws its legend, current values, and playhead time inside the canvas, keeps value ticks on the left and time ticks below, and fills the panel body. Speed and acceleration use the horizontal x/y magnitudes. An in-place clip has a static root bone, so those two pages read the replay-solved body motion of the CBL replay track instead of drawing an empty chart. It only renders the stored result and must not re-run analysis. The timeline and splitters disable text selection, while the search field keeps it. Timeline and chart colors are fixed tokens in `styles/tokens.css`.

Panel resizes go through `core/render/frameResize.ts`. The `ResizeObserver` only records the
request; the stage applies it at the start of the next frame. `ResizeObserver` callbacks run after
the frame callbacks but before the paint, so resizing the drawing buffer there clears a canvas that
was just drawn and composites the preview black during a splitter drag.

### 3.9 Archives

`core/session/archive.ts` owns the `locomotion-studio/archive/*` storage keys: one item per archive,
an index for the menu, and the active archive id. Each item is a named session document plus its
timestamps. Archive names are display names without a file extension; downloads append `.json`.
The demo bundle uses the fixed name `Demo`. `studioStore.saveCurrentArchive` is the only autosave
writer; `state/effects.ts` only schedules it. Importing a session file always creates a new archive.
Deleting the active archive clears the pointer but leaves the in-memory profile untouched.

### 3.10 Asset associations

`core/assets/associate.ts` merges clips from a supplemental same-skeleton asset onto the primary
root and records the pack in `asset.associations`. The supplemental scene is discarded; only clip
tracks and metadata are kept. Removing a pack filters its clip names from the runtime and meta,
reattaches the controller, and picks a fallback clip when the active clip disappears. The demo
bundle records its UAL2 and Expanded packs through the same shape. The four in-place turn clips have
their body yaw stripped, so the demo loader replaces just those clips with the matching `_RM` clip;
the clip name and source label stay with the original pack, and only the track data changes.
Associations are session state, not asset bytes: they require the supplemental file again after a
reload.

### 3.11 Automatic generation

The left 生成 tab lists every clip in the loaded asset with its duration. `generateSelection` stores
clip names and is independent of the export range; the demo bundle starts with its 26 demo clips
checked. Switching clips only selects an existing row; nothing is authored until the designer
starts a run. `core/generate/runner.ts` analyzes the checked clips one at a time on the analyzer's
private clones, reports progress through the `generation` slice, and writes each result with
`applyGeneratedAnimation`. Cancelling aborts the in-flight analysis and keeps the rows already
written.

`core/analysis/rigid.ts` measures each foot's rigid frame motion from its skinned sole points:
translation, yaw rate, and the lowest-point velocity. `postprocess.ts` fits one pivot per contact
from that series with a least-median constant velocity. A flat patch is pinned by its centroid
translation, so a twist in place yields no translation; a rolling foot is pinned by its lowest
point, which is the contact on the floor. A heel or toe probe alone arcs with the yaw and is only
the fallback for analyses without sole samples. A zero pivot is valid and never falls back to a
probe. Pins that agree within 20 mm of displacement over the stance form one cluster; a genuinely
different plant or a role split stays separate. The shared ground is the weighted mean of the
primary cluster, and the analyzer's contact-mean refinement still wins over a single short stable
pin on an unstable loop.
`core/generate/contactMotion.ts` reuses the same pivot and builds a per-stance body-speed profile
from the per-sample translation velocity, trimmed at landing and lift-off; flight interpolates. The
generator uses the profile as the body reference only: the cycle displacement and the entry speed
come from it, while the per-contact fit reads each probe's distance to its own pin. The analyzer,
the preview, and the generator share one pivot. A one-shot is not one treadmill: its entry step, its
push, and its turn imply different speeds and directions. Its reference is a 2D body-velocity track
that averages the loaded feet's pivot velocities at every sample, so double support satisfies both
feet; a flight gap holds the velocity the body left with. A later push plant's ground cannot set the
entry speed. A one-shot's travel axis is the duration-weighted vote of the stance pins
(`measurePinTravelDirection`); clip metadata is accepted only when it agrees with that vote. A
one-shot row keeps its own plant direction when that stance's pin reaches a quarter of the clip's
fastest pin; a shorter pin is a near-static or rolling foot and keeps the clip axis instead. A loop
keeps one shared axis. The design-side inverse reads the probe displacement, so the target is the
visible contact point rather than the model center.
Root-motion clips use a static ground.

`core/generate/autoParameters.ts` is the pure mapping, `core/generate/contactFit.ts` builds the slip
target of every contact, and `core/generate/slipFit.ts` solves the row set. Each grounded probe is
pinned at the keyframe it touches down; every later keyframe of the contact records the horizontal
distance from that probe to its pin. The lower grounded probe carries the load, so a heel-to-toe
roll hands the pin over without counting the roll as slip, and a wrapped stance plays its head
fragment one cycle ahead of its anchor. The target is the displacement that would keep the probe on
its pin, so the fit minimizes the distance the designer sees rather than a resampled speed curve.

The bucket solve reads that displacement as one impulse curve per row. Each row's drive window is
split into 8, 12, or 16 buckets; a unit impulse in one bucket is a step in the cumulative shape, so the
body response is linear in the bucket impulses. One weighted least squares solves every bucket of every
row against every pin of every contact. A loop's zero-net closure is an exact constraint and its
measured cycle displacement is a soft target; a one-shot fixes its measured entry speed. The solve
runs two candidates per structure: a constrained one whose suffix sums stay positive, and a free one.
The free curve may rise above its final sample and fall back, so a stance can brake at the end of its
window. The profile validator accepts both; a trailing negative increment is a reverse impulse, and
the runtime delivers the gross curve delta per tick rather than a share of a remaining denominator.
A generated profile that fails the range or positive-net check is a generator bug, not a viewer
warning. Every plant is replayed on one half-open tick window: the tick
that loads it, the start of its drive clock, and its release all come from the same
`intervalTickWindow`, so load and drive agree on one grid. A seam plant keeps the negative clock it
started on in the previous cycle. A loop's fixed start speed is the measured cycle mean, the same
value the viewport uses; a one-shot fixes its measured entry speed. The score replays the same
periodic closed orbit the viewport shows, so the report cannot describe a different cycle from the
one on screen. The outer pass also tries onset shares of 0, 25, and 50 percent
of the row's maximum, and a shape with flat leading buckets carries the same anticipation without
moving the release tick. The row axis is a signed cable: for two rows the pass tries every sign
combination, so one limb can brake while the other drives and the loop's net stays balanced.

The selection minimizes the largest per-keyframe slip with penalties on the accumulated sole slip and
on the spread of the per-limb maximum. The score is
`maxSlip + 0.5 * visibleSlip + 0.25 * standardDeviation(perLimbMaxSlip)`, so a 0.001 m / 0.05 m row
set loses to a 0.01 m / 0.01 m set, and an equal 0.1 m / 0.1 m set still loses to 0.01 m / 0.01 m;
pure variance is never the objective. The report's `visibleSlipM` is measured on the same periodic
replay and matches the viewport's accumulated sole slip, not a separate single-pass estimate. A row set whose every keyframe slip is at or below the 5 mm target is stored as
`pinned`; otherwise the report says `variance` and carries the per-limb maximum, the relative body
error, and the replay count. The cycle displacement is gated at 10 percent for a loop and 3 percent for
a one-shot; the latter has no next cycle in which to absorb a travel error. The legacy shape search is
still evaluated as a second candidate, so a clip whose contact pattern the buckets cannot represent
keeps the better of the two. A signed lobe fits a carried deceleration and a reverse lobe fits a stance
that slows and then pushes. A one-shot derives its onset seed from the measured still hold; a loop opens
at touchdown. The drive impulse is not capped, and `friction` is derived afterwards. A clip with no
measured travel keeps the binding-cap seed, and a plant whose fitted lobe collapses below the carry floor
keeps that seed too, so no loaded contact is authored as a dead row. A foot yaw is never converted into
an impulse; the readouts and the `contact-yaw` warning report it. A pure pivot authors no rows.

The report also carries `sourceMaxSlipM`, the largest probe residual the measured reference body
path leaves by itself. A value above the 5 mm target is the animation's own probe inconsistency:
the row solve cannot pin a contact tighter than the path it follows. The same floor exists in the
accumulated sole path; a lateral walk or a backward jog can therefore keep visible slip above 5 mm
even when every keyframe is as tight as the source. When a stance needs to decelerate at its end,
the free-tail candidate can pull impulse back there; the constrained candidate cannot. The selection
keeps whichever replay has the lower score. The kernel delivers the gross curve delta, so the
trailing negative increment is a real reverse impulse, not an authoring warning.

A turn in place is pure animation by the root alone: an in-place root whose yaw changes, whose clip
name names a turn, or whose two stance pins point opposite ways has nothing to drive. It authors no
rows, so both the replay and reference body tracks are null; the preview character stays at the
origin and the contact decals stay on the floor instead of following the character.

Generated impulse components are rounded to two decimals and do not snap to a 0.5 N·s grid; the
catalog step is 0.01 N·s. They become the animation's reset defaults. Generated rows are written
only by the Generate tab's explicit button. Switching the timeline clip, loading an animation, or
completing an analysis never rewrites them; a generated row stays as authored until the designer
runs the button again. A manual contact or shape edit clears the automatic flag. Stride, cadence,
and sole count remain binding measures; the stance window and contact indices are rewritten to
match the generated plants so the design checks stay consistent.

### 3.12 Localization

`src/i18n/index.ts` builds one CLIFF catalog from the documents in `src/locales/`. `en-US` is the
source language and the default; `zh-CN` is the only other target. The menu bar and the start card
share one compact switcher, and the choice persists under `cbl-studio.locale`. Switching the locale
re-runs the current analysis because warning messages, event labels, confidence reasons, and readout
rows are text captured at run time; the design-check memo also keys on the active locale. Historical
log entries keep the language they were written in. A new locale adds one document per area beside
the existing pair and one raw import in `src/i18n/resources.ts`.

## 4. Conventions

- UI strings live in CLIFF resources under `src/locales/`; `en-US` is the source language and the
  default locale, and `zh-CN` is the only other target. Identifiers, file names, CSS classes, and
  comments are English. `t()` renders one message; `useT()` subscribes a component to locale changes.
  Entry IDs are globally unique and carry their area prefix (`menu-file-new`, `debug-tab-analysis`).
- Comments follow the Google developer documentation style: present tense, active voice, one
  sentence per idea, no filler. A comment explains a non-obvious decision, not the code.
- Strict TypeScript. No `any` unless a library forces it, and then keep it at the boundary.
- No external network at runtime: no CDN, webfont, remote image, or remote JSON. Icons are inline SVG.
- The demo bundle reads `Demo/Assets` from the repository root; when absent, auto-load skips and
  manual import remains available.
- No placeholder buttons, no fake metrics, no `TODO` shipped in the UI. If something cannot be
  computed, show `N/A` with the reason.
- All numbers in the UI carry a unit and a short definition in a tooltip or an expandable row.
- Dispose Three.js resources, remove listeners, and cancel timers in effect cleanup.
- CSS lives next to its component (`Component.css`) and uses a component prefix class.
- Both side panels share one inspector layout: a 32px tab bar, full-bleed group bands, and
  label-and-control rows with 32px pitch. Editable rows reserve a trailing reset lane; read-only
  analysis rows omit it. Section explanations are hover tips; no section renders a prose paragraph.
- Commands: `npm run typecheck`, `npm test`, `npm run dev`. Feature agents do not run
  `npm run build`, `npm run build:standalone`, `npm run release`, or `npm run e2e`; the lead runs
  those to avoid clobbering shared output.
- Do not edit `package.json`, `package-lock.json`, or files outside your assigned scope. Ask the
  lead through `send_message` when a shared contract has to change.

## 5. Acceptance anchors

The prompt document lists 31 P0 acceptance items. The code owns them like this:

| Area | Owner |
|---|---|
| FR-01, FR-02, AC-06 to AC-09 | `core/assets`, `core/animation`, `components/timeline` |
| FR-03, FR-08, AC-14, AC-15, AC-19 to AC-21 | `components/viewport`, `core/render` |
| FR-04, AC-10 to AC-13 | `components/timeline` |
| FR-05, FR-09, AC-16 to AC-18, AC-23, AC-25 | `core/analysis`, `core/profile`, `core/session` |
| FR-06, AC-17, AC-18, AC-29 | `components/debug-panel` |
| FR-07, AC-22, AC-23 | `components/parameter-panel` |
| AC-01 to AC-05, AC-28, AC-31 | `scripts/`, docs, release |
| AC-24, AC-26, AC-27 | `state/effects`, resource disposal paths |
