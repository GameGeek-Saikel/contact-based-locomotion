# Known failures

The current CTest suite has 80 entries. Three demo probes are known failures; one probe is skipped.

| Test | Current failure |
|---|---|
| CBLDemoFusedTerrainProbe | The 32 degree slope idle now passes; a downhill sprint exceeds its speed gate and the stair sprint keeps no contact. |
| CBLDemoPredictionTrackProbe | Run error 1.28 m, run-brake 0.91 m, run-turn 0.62 m; the run gate is 0.20 m. |
| CBLDemoFusedRunSteerProbe | WA to WD slip p95 3.11 m/s against the 1.30 m/s gate. |

CBLDemoFusedEnterProbe is skipped: the internal reference lab's default UAL1 asset has Sprint_Enter but no Jog enter
clip, so the probe exits with 77 and CTest records a skip. The pure-physics showcase loads UAL_Expanded and exposes
the three Jog_Fwd_Enter clips.

These are drive-quality items in the fused layer. They do not change the kernel, coupling, PCMF, Studio, or the
pure-physics verification.
