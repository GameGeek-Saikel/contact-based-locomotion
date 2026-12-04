import type { ClipRole } from "../../types/common";

/** Name of the bundled demo character and its supplemental packs. */
export const DEMO_BUNDLE_NAME = "UAL1 + UAL2 + UAL_Expanded";

/** Animation pack that supplies a demo clip. */
export type DemoSource = "UAL1" | "UAL2" | "Expanded";

/** Movement family used by the demo filter. */
export type DemoGait = "idle" | "walk" | "jog" | "turn";

/** Travel direction authored into the clip. `none` covers in-place actions. */
export type DemoDirection = "fwd" | "fwd-l" | "fwd-r" | "left" | "right" | "bwd" | "bwd-l" | "bwd-r" | "none";

/** One clip the demo actually loads. The list mirrors Binding.toml and MotionAdapter.cpp. */
export interface DemoClip {
  name: string;
  source: DemoSource;
  gait: DemoGait;
  direction: DemoDirection;
  loop: boolean;
}

/**
 * Clips the demo loads. Each clip is its own animation row; the demo groups them by role for
 * defaults and preview. Jog Enter and the turns are one-shot transitions, and the lean loops are
 * run steering branches. Keep names in sync with the UAL packs and MotionAdapter.cpp.
 */
export const DEMO_CLIPS: readonly DemoClip[] = [
  { name: "Idle_Loop", source: "UAL1", gait: "idle", direction: "none", loop: true },

  { name: "Walk_Fwd_Loop", source: "UAL2", gait: "walk", direction: "fwd", loop: true },
  { name: "Walk_Fwd_L_Loop", source: "UAL2", gait: "walk", direction: "fwd-l", loop: true },
  { name: "Walk_Fwd_R_Loop", source: "UAL2", gait: "walk", direction: "fwd-r", loop: true },
  { name: "Walk_L_Loop", source: "UAL2", gait: "walk", direction: "left", loop: true },
  { name: "Walk_R_Loop", source: "UAL2", gait: "walk", direction: "right", loop: true },
  { name: "Walk_Bwd_Loop", source: "UAL2", gait: "walk", direction: "bwd", loop: true },
  { name: "Walk_Bwd_L_Loop", source: "UAL2", gait: "walk", direction: "bwd-l", loop: true },
  { name: "Walk_Bwd_R_Loop", source: "UAL2", gait: "walk", direction: "bwd-r", loop: true },

  { name: "Jog_Fwd_Loop", source: "UAL1", gait: "jog", direction: "fwd", loop: true },
  { name: "Jog_Fwd_L_Loop", source: "UAL1", gait: "jog", direction: "fwd-l", loop: true },
  { name: "Jog_Fwd_R_Loop", source: "UAL1", gait: "jog", direction: "fwd-r", loop: true },
  { name: "Jog_Left_Loop", source: "UAL1", gait: "jog", direction: "left", loop: true },
  { name: "Jog_Right_Loop", source: "UAL1", gait: "jog", direction: "right", loop: true },
  { name: "Jog_Bwd_Loop", source: "UAL1", gait: "jog", direction: "bwd", loop: true },
  { name: "Jog_Bwd_L_Loop", source: "UAL1", gait: "jog", direction: "bwd-l", loop: true },
  { name: "Jog_Bwd_R_Loop", source: "UAL1", gait: "jog", direction: "bwd-r", loop: true },
  { name: "Jog_Fwd_LeanL_Loop", source: "UAL1", gait: "jog", direction: "fwd", loop: true },
  { name: "Jog_Fwd_LeanR_Loop", source: "UAL1", gait: "jog", direction: "fwd", loop: true },

  { name: "Turn90_L", source: "UAL1", gait: "turn", direction: "left", loop: false },
  { name: "Turn90_R", source: "UAL1", gait: "turn", direction: "right", loop: false },
  { name: "Turn180_L", source: "UAL2", gait: "turn", direction: "left", loop: false },
  { name: "Turn180_R", source: "UAL2", gait: "turn", direction: "right", loop: false },

  { name: "Jog_Fwd_Enter", source: "Expanded", gait: "jog", direction: "fwd", loop: false },
  { name: "Jog_Fwd_L_Enter", source: "Expanded", gait: "jog", direction: "fwd-l", loop: false },
  { name: "Jog_Fwd_R_Enter", source: "Expanded", gait: "jog", direction: "fwd-r", loop: false },
];

const DEMO_BY_NAME = new Map(DEMO_CLIPS.map((clip) => [clip.name, clip]));

/** True when the demo loads this clip. */
export function isDemoClip(name: string): boolean {
  return DEMO_BY_NAME.has(name);
}

/** Metadata for a demo clip, or null for every other clip. */
export function findDemoClip(name: string): DemoClip | null {
  return DEMO_BY_NAME.get(name) ?? null;
}

/** State order and rig-binding measures from Demo/Assets/Config/Binding.toml. */
/** Clip bound to each default animation role. */
export const DEMO_ROLE_CLIPS: Readonly<Partial<Record<ClipRole, string>>> = {
  idle: "Idle_Loop",
  walk: "Walk_Fwd_Loop",
  run: "Jog_Fwd_Loop",
};
