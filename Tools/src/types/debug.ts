/** Debug preview identifiers. Each preview is an independently checkable debug layer. */
export type DebugPreviewKey =
  | "initialContactDecal"
  | "footTrajectory"
  | "slipTrajectory"
  | "floorPenetration"
  | "driveImpulse"
  | "bodyVelocity"
  | "originalAnimation";

import { t } from "../i18n";

/** Debug previews in dock order. */
export const DEBUG_PREVIEW_KEYS: readonly DebugPreviewKey[] = [
  "initialContactDecal",
  "footTrajectory",
  "slipTrajectory",
  "floorPenetration",
  "driveImpulse",
  "bodyVelocity",
  "originalAnimation",
];

/** Dock label and a short hint. Getter properties keep the active locale at render time. */
export const DEBUG_PREVIEW_META: Record<DebugPreviewKey, { label: string; hint: string }> = {
  get initialContactDecal() {
    return { label: t("rig-debug-initial-contact-decal-label"), hint: t("rig-debug-initial-contact-decal-hint") };
  },
  get footTrajectory() {
    return { label: t("rig-debug-foot-trajectory-label"), hint: t("rig-debug-foot-trajectory-hint") };
  },
  get slipTrajectory() {
    return { label: t("rig-debug-slip-trajectory-label"), hint: t("rig-debug-slip-trajectory-hint") };
  },
  get floorPenetration() {
    return { label: t("rig-debug-floor-penetration-label"), hint: t("rig-debug-floor-penetration-hint") };
  },
  get driveImpulse() {
    return { label: t("rig-debug-drive-impulse-label"), hint: t("rig-debug-drive-impulse-hint") };
  },
  get bodyVelocity() {
    return { label: t("rig-debug-body-velocity-label"), hint: t("rig-debug-body-velocity-hint") };
  },
  get originalAnimation() {
    return { label: t("rig-debug-original-animation-label"), hint: t("rig-debug-original-animation-hint") };
  },
};

/** Only the first-contact decal starts enabled; the other layers are opt-in. */
export function createDefaultDebugPreviews(): Record<DebugPreviewKey, boolean> {
  return {
    initialContactDecal: true,
    footTrajectory: false,
    slipTrajectory: false,
    floorPenetration: false,
    driveImpulse: false,
    bodyVelocity: false,
    originalAnimation: false,
  };
}
