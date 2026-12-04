# UAL asset map

The demo uses the Universal Animation Library packs under Demo/Assets. The packs are input data; the CBL demo
samples the clips directly and the Studio analyzes them.

| Asset | Role |
|---|---|
| UAL1.glb | Character skin, Idle, Jog, Jog lean, and turn clips |
| UAL2.glb | Walk clips and additional turns; merged onto the UAL1 skeleton by node name |
| UAL_Expanded.glb | Three Jog entry clips; in-place, zero root displacement |
| UAL_Expanded_RM.glb | Root-motion variant of the three entry clips |

## 26-clip demo set

| Family | Count | Source |
|---|---|---|
| Idle | 1 | UAL1 Idle_Loop |
| Walk | 8 | UAL2: forward, forward-left/right, left, right, backward, backward-left/right |
| Jog | 8 | UAL1: forward, forward-left/right, left, right, backward, backward-left/right |
| Jog lean | 2 | UAL1: Jog_Fwd_LeanL_Loop, Jog_Fwd_LeanR_Loop |
| Turn | 4 | UAL1 Turn90_L/R and UAL2 Turn180_L/R |
| Jog entry | 3 | Expanded: Jog_Fwd_Enter, Jog_Fwd_L_Enter, Jog_Fwd_R_Enter |

The total is 26 clips. The PCMF field keeps 20 locomotion states: Idle, the eight Walk, the eight Jog, the two Jog
lean, and Turn90_L. The showcase adds Turn90_R, Turn180_L/R, and the three entry clips. All names are the full
SourceClip names; the Studio demo filter and the physics showcase use the same list.

## Coverage

- Walk and Jog have eight directions. The diagonal clips are their own animations, not a blend of the cardinal
  directions.
- Jog_Fwd_LeanL/R are the two turn-in-place leans; they are not part of the base direction set.
- Turn90_L/R and Turn180_L/R are one-shot turns with their own contact windows.
- Jog_Fwd_Enter, Jog_Fwd_L_Enter, and Jog_Fwd_R_Enter are one-shot entries. They start on Idle_Loop frame 0 and end on
  the matching Jog_Fwd_*_Loop frame 0.

## Frame convention

The source glTF is Y-up; the runtime rotates it once to the CBL Z-up left-handed world. The source root is folded into
the pelvis, so the clip is in place and the kernel owns displacement. The retarget maps the source skeleton to the
character by bone name and lifts the visible root by the sole plane. The root-motion variant is only for extracting
the source travel; the demo's in-place clips do not consume it.

## Expanded supplement

UAL_Expanded.glb is in place with zero root displacement; UAL_Expanded_RM.glb carries the root motion. Each contains
three clips: Jog_Fwd_Enter for a forward start, Jog_Fwd_L_Enter and Jog_Fwd_R_Enter for the +-45 degree diagonal
starts. The diagonal entries keep the body facing forward at frame 0, turn toward their loop facing while the feet
are planted, and converge to the diagonal loop at the end. The final frame equals the corresponding loop frame 0.

## Reproduction

    python Build/tools/ual_inventory.py
    python Tools/GenerateExpandedEntry.py

The inventory writes Build/out/dev/ual_inventory.json and ual_inventory.md. The generator writes both Expanded files
under Demo/Assets/AiExpandedAssets.
