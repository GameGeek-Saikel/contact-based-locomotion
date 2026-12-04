CBL - Contact-Based Locomotion
Windows demo build 0.1.0
=========================

What this is
------------
A portable Win64 build of the CBL reference demo. One process runs the deterministic
CBL kernel, the contact rows in Demo/Assets/Config, and the Quaternius UAL clips.
No installation, no engine, no network access.

Requirements
------------
- Windows 10 or 11, 64-bit
- A GPU and driver that expose OpenGL 3.3 core
- About 130 MB of free disk space

Run
---
Double-click Run-CBLDemo.bat. It starts the pure-physics layer and writes the logs to
logs/ in this folder. CBLDemo.exe starts the same layer, but resolves its own log root
from the executable path; the launcher is the supported entry point.

The pure-physics layer plays one authored clip at a time. The physics panel selects the
clip; the terrain comes from the command line:

  CBLDemo.exe --mode physics --terrain flat
  CBLDemo.exe --mode physics --terrain slope --primitive 1
  CBLDemo.exe --mode physics --terrain stairs
  CBLDemo.exe --mode animation      pure-animation layer
  CBLDemo.exe --mode fused          fused layer: kernel plus the PCMF motion field
  CBLDemo.exe --help

Controls
--------
W / S forward or back, A / D strafe, Left / Right turn, Shift run, drag to orbit,
wheel to zoom, F1 toggles the HUD, R resets, Ctrl+Q quits.

What to look at
---------------
- Slope: pick Walk_Fwd_Loop or a jog clip on --terrain slope, an endless 18.26-degree
  incline. The sole probe plants the foot on the surface and tilts it to the terrain
  normal; the load drops to m g cos theta.
  The kernel adds the per-limb ground-strength support, so the same contact row keeps the
  gait on the incline without a slope-specific row.
- Flat ground: sin(theta) = 0, so the support term is zero and every row runs exactly as
  authored.
- Stairs: the foot adapter follows the treads; the body height is a support plan.
- The HUD reports kernel force, foot load, displacement, speed, slip and the committed
  directive per limb.

Files
-----
  CBLDemo.exe            the demo (statically linked SDL3 built into the binary)
  Demo/Assets/           project config, locomotion profile and the UAL GLB assets
  Run-CBLDemo.bat        launcher
  logs/                  per-run session logs (created by the launcher)
  LICENSE                MIT

Troubleshooting
---------------
- "pcml: UAL model load failed": Demo/Assets must stay next to CBLDemo.exe.
- A black window or an OpenGL error: the driver does not expose OpenGL 3.3 core. Update
  the GPU driver; a remote desktop session may not provide a core profile.
- Start from Run-CBLDemo.bat if the demo cannot find its assets after you move the folder.

Assets and licence
------------------
The sample character and its 26 clips are the Quaternius Universal Animation Library
(CC0 1.0). Borrowed components keep their own licences. The kernel, demo, tests and
benchmarks are MIT; the full documentation is in the GitHub repository
https://github.com/GameGeek-Saikel/contact-based-locomotion
