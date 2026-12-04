CBL Parameter Studio
Single-file build 1.0.0 with the CC0 demo assets
================================================

Run
---
1. Extract the archive.
2. Double-click Run-Studio.bat.

The launcher serves this folder on http://127.0.0.1 and opens the Studio in your default
browser. 'Load demo assets' (File menu or the empty-state prompt) then reads the bundled
Demo/Assets packs over loopback, so all 26 clips are available without any download.
The listener binds to the loopback interface only. Stop it with Ctrl+C in the console
window once you are done.

Without the launcher
---------------------
Double-clicking locomotion-studio.html opens the same app. Browsers forbid a local file page
from fetching sibling files, so "Load demo assets" asks once for a folder: choose the folder
that contains this README, and the Studio reads the six GLBs from it.

Why the launcher
----------------
Run-Studio.bat serves the package on 127.0.0.1, so "Load demo assets" reads Demo/Assets
without a folder prompt and the Studio runs on a normal web origin, which is closer to how
it behaves in development.

What is here
------------
  Run-Studio.bat          local launcher (recommended)
  Serve-Studio.ps1        loopback file server used by the launcher
  locomotion-studio.html  single-file app, runs offline
  dist/                   multi-file build for static hosting
  Demo/Assets/            CC0 UAL packs and the demo config
  README.md               Studio manual
  THIRD_PARTY_NOTICES.md  third-party licences
  LICENSE                 MIT

Dataset and licence
-------------------
MIT. The sample character and its clips are the Quaternius Universal Animation Library
(CC0 1.0). Third-party packages keep their own licences.
