/** Confidence grading with human-readable reasons, following the specification section 5.9. */

import type { AnalysisConfidence, AnalysisWarning, ContactInterval } from "../../types/analysis";
import type { Confidence, Foot } from "../../types/common";
import type { BoneSlot, SoleMethod } from "../../types/rig";
import { BONE_SLOT_LABEL } from "../../types/rig";
import { t } from "../../i18n";

/** Everything the confidence grader inspects. */
export interface ConfidenceInput {
  missingBones: readonly BoneSlot[];
  requiredBonesResolved: boolean;
  sampleCount: number;
  effectiveSampleRateHz: number;
  durationS: number;
  contacts: readonly ContactInterval[];
  /** True when contact events alternate between the two feet. */
  alternatingContacts: boolean;
  warnings: readonly AnalysisWarning[];
  soleMethod: Record<Foot, SoleMethod>;
  comBoneCount: number;
  slipAvailable: boolean;
}

function alternatingCount(contacts: readonly ContactInterval[]): number {
  let alternating = 0;
  for (let index = 1; index < contacts.length; index += 1) {
    if ((contacts[index - 1] as ContactInterval).foot !== (contacts[index] as ContactInterval).foot) alternating += 1;
  }
  return alternating;
}

/** Grade the analysis confidence and explain every limiting factor. */
export function gradeConfidence(input: ConfidenceInput): AnalysisConfidence {
  const reasons: string[] = [];
  const missingLabels = input.missingBones.map((slot) => BONE_SLOT_LABEL[slot]);
  const warnOrError = input.warnings.filter((warning) => warning.severity !== "info");
  const severe = input.warnings.some((warning) => warning.severity === "error");
  const hasInvalidMotion = input.warnings.some(
    (warning) =>
      (warning.code === "foot-penetration" ||
        warning.code === "sample-spike" ||
        warning.code === "acceleration-spike" ||
        warning.code === "unit-scale-suspect") &&
      warning.severity !== "info",
  );

  const positive: string[] = [];
  if (input.requiredBonesResolved) positive.push(t("analysis-confidence-required-bones"));
  if (input.sampleCount >= 30 && input.effectiveSampleRateHz >= 30) {
    positive.push(t("analysis-confidence-sampling", {
      count: input.sampleCount,
      rate: input.effectiveSampleRateHz.toFixed(1),
    }));
  }
  if (input.alternatingContacts) {
    positive.push(t("analysis-confidence-alternation", {
      count: input.contacts.length,
      alternating: alternatingCount(input.contacts),
    }));
  }
  if (!hasInvalidMotion) positive.push(t("analysis-confidence-clean-motion"));

  const limits: string[] = [];
  if (input.missingBones.length > 0) {
    limits.push(t("analysis-confidence-missing-bones", { bones: missingLabels.join(t("analysis-list-separator")) }));
  }
  if (input.contacts.length === 0) limits.push(t("analysis-confidence-no-contacts"));
  else if (!input.alternatingContacts) limits.push(t("analysis-confidence-not-alternating"));
  if (input.soleMethod.left === "bone-offset" || input.soleMethod.right === "bone-offset") {
    limits.push(t("analysis-confidence-bone-offset-sole"));
  }
  if (!input.slipAvailable) limits.push(t("analysis-confidence-in-place-slip"));
  if (input.comBoneCount < 3) limits.push(t("analysis-confidence-few-com-bones"));
  if (warnOrError.length > 0) limits.push(t("analysis-confidence-warning-count", { count: warnOrError.length }));

  let level: Confidence = "medium";
  if (!input.requiredBonesResolved || input.contacts.length === 0 || input.sampleCount < 8 || input.durationS < 0.2) {
    level = "low";
  } else if (severe) {
    level = "low";
  } else if (
    input.requiredBonesResolved &&
    input.sampleCount >= 30 &&
    input.effectiveSampleRateHz >= 30 &&
    input.alternatingContacts &&
    warnOrError.length === 0 &&
    !hasInvalidMotion
  ) {
    level = "high";
  }

  if (level === "high") {
    reasons.push(...positive);
    for (const limit of limits) reasons.push(limit);
  } else {
    reasons.push(...limits);
    reasons.push(...positive);
  }
  if (reasons.length === 0) reasons.push(t("analysis-confidence-insufficient"));

  return { level, reasons };
}
