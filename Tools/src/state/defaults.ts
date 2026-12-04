import type { RigMapping, SoleReport } from "../types/rig";
import { t } from "../i18n";

/** Unmapped bones with an explicit reason, so the rig tab never shows blank rows. */
export function createDefaultRigMapping(): RigMapping {
  const empty = (reason: string) => ({
    bone: null,
    confidence: "low" as const,
    source: "unmapped" as const,
    reason,
    candidates: [],
  });
  return {
    root: empty(t("store-rig-reason-no-asset")),
    hips: empty(t("store-rig-reason-no-asset")),
    leftFoot: empty(t("store-rig-reason-no-asset")),
    rightFoot: empty(t("store-rig-reason-no-asset")),
    leftToe: empty(t("store-rig-reason-no-asset")),
    rightToe: empty(t("store-rig-reason-no-asset")),
  };
}

/** Fallback sole estimates: bone offset with zero offset until the loader measures. */
export function createDefaultSoleReport(): SoleReport {
  return {
    left: {
      method: "bone-offset",
      offsetM: 0,
      pointCount: 0,
      referenceBone: null,
      bindLowestHeightM: null,
      note: t("store-sole-note-not-estimated"),
    },
    right: {
      method: "bone-offset",
      offsetM: 0,
      pointCount: 0,
      referenceBone: null,
      bindLowestHeightM: null,
      note: t("store-sole-note-not-estimated"),
    },
  };
}
