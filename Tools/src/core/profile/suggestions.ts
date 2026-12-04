import type { Foot } from "../../types/common";
import type { AnalysisResult } from "../../types/analysis";
import type { LocomotionProfile, Suggestion } from "../../types/profile";
import type { TuningSettings } from "../../types/settings";
import { t } from "../../i18n";

/** Inputs of the suggestion builder. */
export interface SuggestionInput {
  analysis: AnalysisResult;
  profile: LocomotionProfile;
  tuning: TuningSettings;
  gravityMps2: number;
}

function fixed(value: number, digits = 3): string {
  return value.toFixed(digits);
}

/** Animations that receive suggestions for a clip role. */
export function suggestionAnimations(profile: LocomotionProfile, role: AnalysisResult["clipRole"]) {
  return profile.animations.filter((animation) => animation.role === role);
}

/**
 * Build suggestions from the measured metrics. A suggestion is a proposal: nothing is
 * written until the designer adopts it.
 */
export function buildSuggestions(input: SuggestionInput): Suggestion[] {
  const { analysis } = input;
  const { metrics, confidence } = analysis;
  const suggestions: Suggestion[] = [];
  const targets = suggestionAnimations(input.profile, analysis.clipRole);
  const level = confidence.level;

  const meanStance =
    metrics.contact.leftCount > 0 && metrics.contact.rightCount > 0
      ? (metrics.contact.leftContactTimeS / metrics.contact.leftCount +
          metrics.contact.rightContactTimeS / metrics.contact.rightCount) /
        2
      : null;

  for (const animation of targets) {
    if (animation.role === "idle") continue;
    if (metrics.gait.strideLengthM !== null) {
      suggestions.push({
        paramId: "binding.strideM",
        animationId: animation.id,
        value: metrics.gait.strideLengthM,
        unit: "m",
        label: t("suggest-stride-label", { anim: animation.animId }),
        basis: t("suggest-stride-basis", {
          source: metrics.gait.strideSource === "root-motion"
            ? t("suggest-stride-source-root-motion")
            : t("suggest-stride-source-in-place"),
          value: fixed(metrics.gait.strideLengthM),
        }),
        confidence: level,
      });
    }
    if (metrics.gait.cycleFrequencyCpm !== null) {
      suggestions.push({
        paramId: "binding.cadenceMaxHz",
        animationId: animation.id,
        value: metrics.gait.cycleFrequencyCpm / 60,
        unit: "Hz",
        label: t("suggest-cadence-label", { anim: animation.animId }),
        basis: t("suggest-cadence-basis", { value: fixed(metrics.gait.cycleFrequencyCpm, 2) }),
        confidence: level,
      });
    }
    if (meanStance !== null) {
      suggestions.push({
        paramId: "binding.stanceWindowS",
        animationId: animation.id,
        value: meanStance,
        unit: "s",
        label: t("suggest-stance-label", { anim: animation.animId }),
        basis: t("suggest-stance-basis", { value: fixed(meanStance) }),
        confidence: level,
      });
    }
    const points = Math.max(
      analysis.sole.left.method === "skinned-vertices" ? analysis.sole.left.pointCount : 0,
      analysis.sole.right.method === "skinned-vertices" ? analysis.sole.right.pointCount : 0,
    );
    if (points > 0) {
      suggestions.push({
        paramId: "binding.solePointCount",
        animationId: animation.id,
        value: Math.min(4, Math.max(1, points)),
        unit: t("profile-unit-sole-points"),
        label: t("suggest-sole-points-label", { anim: animation.animId }),
        basis: t("suggest-sole-points-basis", { count: points }),
        confidence: level,
      });
    }
  }

  const maxYaw = metrics.root.maxYawRateRadS;
  const p95 = metrics.root.p95SpeedMps;
  if (maxYaw !== null && p95 !== null && p95 > 0) {
    suggestions.push({
      paramId: "character.turnAccel",
      value: p95 * Math.abs(maxYaw),
      unit: "m/s²",
      label: t("suggest-turn-accel-label"),
      basis: t("suggest-turn-accel-basis", { speed: fixed(p95), yaw: fixed(Math.abs(maxYaw), 3) }),
      confidence: "low",
    });
  }
  if (maxYaw !== null) {
    suggestions.push({
      paramId: "character.pivotRate",
      value: (Math.abs(maxYaw) * 180) / Math.PI,
      unit: "deg/s",
      label: t("suggest-pivot-label"),
      basis: t("suggest-pivot-basis", { value: fixed(Math.abs(maxYaw) * (180 / Math.PI), 1) }),
      confidence: "low",
    });
  }
  if (metrics.foot.maxFootLiftM !== null) {
    suggestions.push({
      paramId: "gait.maxFootLiftM",
      value: metrics.foot.maxFootLiftM,
      unit: "m",
      label: t("suggest-foot-lift-label"),
      basis: t("suggest-foot-lift-basis", { value: fixed(metrics.foot.maxFootLiftM) }),
      confidence: level,
    });
  }
  if (metrics.jump.detected && metrics.jump.jumpHeightM !== null) {
    suggestions.push({
      paramId: "jump.heightM",
      value: metrics.jump.jumpHeightM,
      unit: "m",
      label: t("suggest-jump-height-label"),
      basis: t("suggest-jump-height-basis", { value: fixed(metrics.jump.jumpHeightM) }),
      confidence: "low",
    });
  }
  if (metrics.jump.detected && metrics.jump.takeoffSpeedMps !== null) {
    suggestions.push({
      paramId: "jump.takeoffSpeedMps",
      value: metrics.jump.takeoffSpeedMps,
      unit: "m/s",
      label: t("suggest-takeoff-label"),
      basis: t("suggest-takeoff-basis", { value: fixed(metrics.jump.takeoffSpeedMps) }),
      confidence: "low",
    });
  }

  return suggestions;
}

/** Find the suggestion for one parameter row, if any. */
export function findSuggestion(
  suggestions: readonly Suggestion[],
  paramId: string,
  animationId?: string,
  foot?: Foot,
): Suggestion | undefined {
  return suggestions.find(
    (entry) =>
      entry.paramId === paramId &&
      (animationId === undefined || entry.animationId === animationId) &&
      (foot === undefined || entry.foot === foot),
  );
}
