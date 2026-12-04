# CBL Parameter Studio

A browser workbench for CBL locomotion data. It imports a UAL clip, measures contact windows and
foot paths, authors the per-animation contact rows, generates and checks the drive bank, and
previews the CBL replay. It is not a runtime and never writes kernel state; the Demo and kernel
hosts read what it exports.

## Requirements

- A current Chromium-based browser (Edge or Chrome). No server, account, or network access is
  needed.
- About 130 MB of free disk space for the bundled CC0 packs.

## Run

    Run-Studio.bat

The launcher serves this folder on `http://127.0.0.1` and opens the Studio. Choose
"Load demo assets" in the start dialog (or File > Load demo assets) and all 26 authored clips
load from `Demo/Assets`.

Double-clicking `locomotion-studio.html` also works. A local file page cannot fetch its sibling
files, so "Load demo assets" asks once for a folder: pick the folder that contains this README.

## Workflow

1. Generate page: import a UAL GLB and select the skeleton and clips.
2. Analysis page: read contact windows, foot trajectories, root motion, speed, and friction
   demand.
3. Parameters page: author friction, onset, impulse, curve, brake, and split per animation,
   limb, and contact segment.
4. Compute the automatic parameters, then review slip, contact, and power; correct by hand where
   needed.
5. Preview the CBL replay in the viewport against the measured ghost.
6. Export `LocomotionProfile.toml`, `ProjectConfig.toml`, or a drive bank.

Stride, cadence, stance window, and clip entry speed come from the analysis, not from typing.

## Viewport preview

In-place clips use the CBL debug replay: the ground stays fixed, the character advances by the
integrated replay displacement, and the raw-animation ghost follows the measured reference
displacement. The two diverge where the rows do not reproduce the clip, which is the residual to
inspect. The drive is delivered by the curve's cumulative share; brake rows run backward first,
then forward. The preview does not clip against the friction cone and does not simulate stops,
reversal input, or the kernel transition brake. It is a visual debug view, not physical
acceptance.

The debug bar toggles seven layers: contact projection decal, foot trajectory, sole slip, floor
penetration, drive impulse, body velocity, and the raw-animation ghost. The curve window switches
between root speed, root acceleration, foot height, and friction demand.

## Data

| Document | Content |
|---|---|
| `LocomotionProfile.toml` | Signed contact rows per animation, limb, and contact segment |
| `ProjectConfig.toml` | Character, world, analysis settings, and the animation/limb binding |

## Demo assets

`Demo/Assets` holds the Quaternius Universal Animation Library packs (CC0 1.0): UAL1 as the
primary character, UAL2 and the Jog-entry supplement for clips, and the `_RM` packs for the turn
root rotation. `Demo/Assets/Config` holds the demo locomotion profile and project config.

## Files

| Path | Content |
|---|---|
| `locomotion-studio.html` | Single-file app; runs offline |
| `dist/` | Multi-file build for static hosting |
| `README-FIRST.txt` | Short package instructions |
| `README.md` | This manual |
| `Demo/Assets/` | CC0 packs and demo config |
| `THIRD_PARTY_NOTICES.md` | Third-party licences |
| `LICENSE` | MIT |

## Licence

MIT. The sample character and clips are the Quaternius Universal Animation Library (CC0 1.0).
Third-party packages keep their own licences.
