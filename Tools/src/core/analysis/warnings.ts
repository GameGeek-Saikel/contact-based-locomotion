/** Analysis warnings. Every code maps to the review list in the specification section 5.9. */

import type { AnalysisMetrics, AnalysisWarning, AnalysisWarningCode, ContactInterval } from "../../types/analysis";
import type { Foot } from "../../types/common";
import { FEET } from "../../types/common";
import type { BoneSlot, SoleMethod } from "../../types/rig";
import { BONE_SLOT_LABEL, OPTIONAL_BONE_SLOTS, REQUIRED_BONE_SLOTS } from "../../types/rig";
import type { AnalysisSettings, TuningSettings } from "../../types/settings";
import { t } from "../../i18n";

/** Everything the warning builder inspects. */
export interface WarningInput {
  durationS: number;
  sampleCount: number;
  effectiveSampleRateHz: number;
  requestedSampleRateHz: number;
  missingBones: readonly BoneSlot[];
  contacts: readonly ContactInterval[];
  metrics: AnalysisMetrics;
  settings: AnalysisSettings;
  tuning: TuningSettings;
  /** False for one-shot transitions; balance/friction expectations are relaxed. */
  clipLoop: boolean;
  rootMotionDetected: "root-motion" | "in-place";
  /** Deepest sole height below the world ground plane, m. Negative when penetrating. */
  penetrationM: number | null;
  penetrationTimeRange: [number, number] | null;
  /** Largest horizontal root acceleration magnitude, m/s². */
  maxRootHorizontalAccelerationMps2: number | null;
  /** Largest single-sample horizontal root displacement speed, m/s. */
  maxRootStepSpeedMps: number | null;
  /** Mean COM height, m. */
  comMeanHeightM: number | null;
  /** Seconds with a low-speed COM outside a valid support polygon. */
  outsideSupportLowSpeedS: number;
  outsideSupportRange: [number, number] | null;
  /** Number of skeleton bones used by the COM estimate. */
  comBoneCount: number;
  /** False when an in-place clip cannot separate slip from virtual ground motion. */
  slipAvailable: boolean;
  /** True when a sampled value was not finite. */
  invalidSamples: boolean;
  /** Effective sole method used per foot. */
  soleMethod: Record<Foot, SoleMethod>;
}

const WARNING_ORDER: readonly AnalysisWarningCode[] = [
  "missing-bones",
  "no-stable-contact",
  "foot-penetration",
  "contact-slip",
  "contact-yaw",
  "com-outside-support",
  "acceleration-spike",
  "friction-high",
  "clip-too-short",
  "in-place-clip",
  "root-motion-mismatch",
  "sample-spike",
  "unit-scale-suspect",
  "degenerate-skeleton",
];

function fixed(value: number, digits: number): string {
  return value.toFixed(digits);
}

function boneList(slots: readonly BoneSlot[]): string {
  return slots.map((slot) => BONE_SLOT_LABEL[slot]).join(t("warn-list-separator"));
}

/** Build the warning list in the stable review order. */
export function buildWarnings(input: WarningInput): AnalysisWarning[] {
  const warnings: AnalysisWarning[] = [];
  const { metrics } = input;

  const requiredMissing = input.missingBones.filter((slot) => REQUIRED_BONE_SLOTS.includes(slot));
  const optionalMissing = input.missingBones.filter((slot) => OPTIONAL_BONE_SLOTS.includes(slot));
  if (requiredMissing.length > 0) {
    warnings.push({
      code: "missing-bones",
      severity: "error",
      message: t("warn-missing-required", { bones: boneList(requiredMissing) }),
    });
  } else if (optionalMissing.length > 0) {
    warnings.push({
      code: "missing-bones",
      severity: "warn",
      message: t("warn-missing-optional", { bones: boneList(optionalMissing) }),
      detail: t("warn-missing-optional-detail"),
    });
  }

  if (input.contacts.length === 0) {
    warnings.push({
      code: "no-stable-contact",
      severity: "warn",
      message: t("warn-no-stable-contact"),
      detail: t("warn-no-stable-contact-detail"),
    });
  }

  // A small amount of sole penetration is normal in locomotion animation and keeps the foot
  // visually planted; the designer sets the depth that is worth reporting.
  const penetrationTolerance = input.settings.penetrationToleranceM;
  if (input.penetrationM !== null && input.penetrationM < -penetrationTolerance) {
    warnings.push({
      code: "foot-penetration",
      severity: "warn",
      message: t("warn-foot-penetration", {
        depth: fixed(-input.penetrationM, 3),
        limit: fixed(penetrationTolerance, 3),
      }),
      detail: t("warn-foot-penetration-detail"),
      ...(input.penetrationTimeRange === null ? {} : { timeRange: input.penetrationTimeRange }),
    });
  }

  let maxSlip = 0;
  for (const contact of input.contacts) {
    if (contact.slipDistanceM > maxSlip) maxSlip = contact.slipDistanceM;
  }
  if (input.slipAvailable && maxSlip > input.settings.slipThresholdM) {
    const exceedsProjectLimit = maxSlip > input.tuning.slipLimitM;
    warnings.push({
      code: "contact-slip",
      severity: "warn",
      message: t("warn-contact-slip", {
        slip: fixed(maxSlip, 3),
        limit: fixed(input.settings.slipThresholdM, 3),
      }),
      detail: exceedsProjectLimit
        ? t("warn-contact-slip-detail-project", { limit: fixed(input.tuning.slipLimitM, 3) })
        : t("warn-contact-slip-detail-check"),
    });
  }

  // A foot yawing while it plants is a rotation, not a linear displacement. No contact impulse can
  // remove it, so report it next to the slip instead of letting the generator chase it.
  let yawContact: ContactInterval | null = null;
  for (const contact of input.contacts) {
    if (contact.yawRad === undefined) continue;
    if (yawContact === null || Math.abs(contact.yawRad) > Math.abs(yawContact.yawRad ?? 0)) yawContact = contact;
  }
  if (yawContact !== null && Math.abs(yawContact.yawRad ?? 0) > 0.175) {
    const footLabel = BONE_SLOT_LABEL[yawContact.foot === "left" ? "leftFoot" : "rightFoot"];
    const degrees = (Math.abs(yawContact.yawRad ?? 0) * 180) / Math.PI;
    const rate = (Math.abs(yawContact.yawRateRadS ?? 0) * 180) / Math.PI;
    warnings.push({
      code: "contact-yaw",
      severity: "info",
      message: t("warn-contact-yaw", { foot: footLabel, degrees: fixed(degrees, 1), rate: fixed(rate, 1) }),
      detail: t("warn-contact-yaw-detail"),
    });
  }

  if (input.clipLoop && input.outsideSupportLowSpeedS > 0.2) {
    warnings.push({
      code: "com-outside-support",
      severity: "warn",
      message: t("warn-com-outside-support", { seconds: fixed(input.outsideSupportLowSpeedS, 2) }),
      detail: t("warn-com-outside-support-detail"),
      ...(input.outsideSupportRange === null ? {} : { timeRange: input.outsideSupportRange }),
    });
  }

  const accelerationLimit = input.settings.gravityMps2 * 2;
  if (input.maxRootHorizontalAccelerationMps2 !== null && input.maxRootHorizontalAccelerationMps2 > accelerationLimit) {
    warnings.push({
      code: "acceleration-spike",
      severity: "warn",
      message: t("warn-acceleration-spike", {
        peak: fixed(input.maxRootHorizontalAccelerationMps2, 1),
        limit: fixed(accelerationLimit, 1),
      }),
      detail: t("warn-acceleration-spike-detail"),
    });
  }

  const friction = metrics.force.maxFrictionRequiredGrounded;
  // A one-shot transition launches from rest, so the in-place kinematic force estimate is not a
  // valid friction requirement. Only evaluate friction for loop clips with a usable ground frame.
  if (input.clipLoop && input.slipAvailable && friction !== null && friction > input.tuning.muStatic) {
    warnings.push({
      code: "friction-high",
      severity: "warn",
      message: t("warn-friction-high", {
        friction: fixed(friction, 2),
        limit: fixed(input.tuning.muStatic, 2),
      }),
      detail: t("warn-friction-high-detail"),
    });
  }

  if (input.durationS < 0.5) {
    warnings.push({
      code: "clip-too-short",
      severity: input.durationS < 0.3 ? "warn" : "info",
      message: t("warn-clip-too-short", { duration: fixed(input.durationS, 2), count: input.sampleCount }),
    });
  }

  if (input.rootMotionDetected === "in-place" && input.settings.rootMotionMode === "auto" && input.durationS > 0.5) {
    warnings.push({
      code: "in-place-clip",
      severity: "info",
      message: input.clipLoop ? t("warn-in-place-loop") : t("warn-in-place-transition"),
      detail: t("warn-in-place-detail"),
    });
  }

  const impliedSpeed =
    metrics.gait.strideLengthM !== null && metrics.gait.cycleFrequencyCpm !== null
      ? (metrics.gait.strideLengthM * metrics.gait.cycleFrequencyCpm) / 60
      : null;
  const rootSpeed = metrics.root.meanSpeedMps;
  if (
    input.rootMotionDetected === "root-motion" &&
    impliedSpeed !== null &&
    rootSpeed !== null &&
    rootSpeed > 0.05 &&
    impliedSpeed > 0.01
  ) {
    const relative = Math.abs(impliedSpeed - rootSpeed) / Math.max(rootSpeed, impliedSpeed);
    if (relative > 0.5) {
      warnings.push({
        code: "root-motion-mismatch",
        severity: "warn",
        message: t("warn-root-motion-mismatch", { root: fixed(rootSpeed, 2), implied: fixed(impliedSpeed, 2) }),
        detail: t("warn-root-motion-mismatch-detail"),
      });
    }
  }

  if (input.invalidSamples) {
    warnings.push({
      code: "sample-spike",
      severity: "warn",
      message: t("warn-sample-spike-invalid"),
    });
  } else if (input.maxRootStepSpeedMps !== null && input.maxRootStepSpeedMps > 20) {
    warnings.push({
      code: "sample-spike",
      severity: "warn",
      message: t("warn-sample-spike-jump", { speed: fixed(input.maxRootStepSpeedMps, 1) }),
      detail: t("warn-sample-spike-detail"),
    });
  }

  if (input.comMeanHeightM !== null && (input.comMeanHeightM < 0.05 || input.comMeanHeightM > 4)) {
    warnings.push({
      code: "unit-scale-suspect",
      severity: "warn",
      message: t("warn-unit-scale", { height: fixed(input.comMeanHeightM, 2) }),
      detail: t("warn-unit-scale-detail"),
    });
  }

  if (input.comBoneCount < 2) {
    warnings.push({
      code: "degenerate-skeleton",
      severity: "warn",
      message: t("warn-degenerate-skeleton"),
      detail: t("warn-degenerate-skeleton-detail"),
    });
  }

  const order = new Map<AnalysisWarningCode, number>();
  WARNING_ORDER.forEach((code, index) => order.set(code, index));
  return warnings.sort((a, b) => (order.get(a.code) ?? 0) - (order.get(b.code) ?? 0));
}

/** True when both feet were mapped and their soles came from skinned vertices. */
export function hasSkinnedSoles(soleMethod: Record<Foot, SoleMethod>): boolean {
  return FEET.every((foot) => soleMethod[foot] === "skinned-vertices");
}
