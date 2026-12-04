/**
 * Metric readout table. IDs are stable English keys; labels, groups, definitions, units, and
 * caveats are user-facing and localized. The array order is the display order. Null metrics
 * display N/A and carry the reason in `note` when the caller knows one.
 */

import type { AnalysisMetrics, MetricReadout } from "../../types/analysis";
import { NOT_AVAILABLE, formatPercent } from "../../lib/format";
import { t } from "../../i18n";

/** Context that supplies N/A reasons and estimate labels. */
export interface ReadoutContext {
  metrics: AnalysisMetrics;
  /** Reason the stride is unavailable, or null when it is available. */
  strideNote: string | null;
  /** Reason the slip metrics are unavailable, or null. */
  slipNote: string | null;
  /** Reason the support metrics are unavailable, or null. */
  supportNote: string | null;
  /** Reason no jump was identified, or null when one was identified. */
  jumpNote: string | null;
  /** True when the stride comes from the in-place virtual-ground estimate. */
  strideIsEstimate: boolean;
  /** Standard caveat appended to every force row. */
  forceNote: string;
}

type ReadoutGroup = MetricReadout["group"];

function fixed(value: number | null, unit: string, digits: number): string {
  if (value === null || !Number.isFinite(value)) return NOT_AVAILABLE;
  return unit.length > 0 ? value.toFixed(digits) + " " + unit : value.toFixed(digits);
}

function asPercent(value: number | null, digits = 1): string {
  if (value === null || !Number.isFinite(value)) return NOT_AVAILABLE;
  return formatPercent(value, digits);
}

function asInteger(value: number | null, unit: string): string {
  if (value === null || !Number.isFinite(value)) return NOT_AVAILABLE;
  return unit.length > 0 ? String(Math.round(value)) + " " + unit : String(Math.round(value));
}

function row(
  id: string,
  group: ReadoutGroup,
  label: string,
  value: number | null,
  unit: string,
  digits: number,
  definition: string,
  note?: string,
): MetricReadout {
  return {
    id,
    group,
    label,
    display: fixed(value, unit, digits),
    value,
    unit,
    definition,
    ...(note === undefined ? {} : { note }),
  };
}

function percentRow(
  id: string,
  group: ReadoutGroup,
  label: string,
  value: number | null,
  definition: string,
  note?: string,
): MetricReadout {
  return {
    id,
    group,
    label,
    display: asPercent(value),
    value,
    unit: "%",
    definition,
    ...(note === undefined ? {} : { note }),
  };
}

function countRow(
  id: string,
  group: ReadoutGroup,
  label: string,
  value: number,
  definition: string,
): MetricReadout {
  const unit = t("readout-unit-contacts");
  return {
    id,
    group,
    label,
    display: asInteger(value, unit),
    value,
    unit,
    definition,
  };
}

/** Build the full readout table in display order. */
export function buildReadouts(context: ReadoutContext): MetricReadout[] {
  const { metrics } = context;
  const rows: MetricReadout[] = [];
  const root = t("readout-group-root");
  const contact = t("readout-group-contact");
  const gait = t("readout-group-gait");
  const foot = t("readout-group-foot");
  const com = t("readout-group-com");
  const force = t("readout-group-force");
  const jump = t("readout-group-jump");
  const frames = t("readout-unit-frames");
  const stepsPerMinute = t("readout-unit-steps-per-minute");
  const cyclesPerMinute = t("readout-unit-cycles-per-minute");

  rows.push(
    row("root.duration", root, t("readout-root-duration-label"), metrics.durationS, "s", 3, t("readout-root-duration-def")),
    row("root.sampleCount", root, t("readout-root-sample-count-label"), metrics.sampleCount, frames, 0, t("readout-root-sample-count-def")),
    row("root.effectiveSampleRate", root, t("readout-root-effective-sample-rate-label"), metrics.effectiveSampleRateHz, "Hz", 2, t("readout-root-effective-sample-rate-def")),
    row("root.horizontalDisplacement", root, t("readout-root-horizontal-displacement-label"), metrics.root.horizontalDisplacementM, "m", 3, t("readout-root-horizontal-displacement-def")),
    row("root.forwardDisplacement", root, t("readout-root-forward-displacement-label"), metrics.root.forwardDisplacementM, "m", 3, t("readout-root-forward-displacement-def"), metrics.root.forwardDisplacementM === null ? t("readout-root-forward-displacement-note") : undefined),
    row("root.meanSpeed", root, t("readout-root-mean-speed-label"), metrics.root.meanSpeedMps, "m/s", 3, t("readout-root-mean-speed-def")),
    row("root.medianSpeed", root, t("readout-root-median-speed-label"), metrics.root.medianSpeedMps, "m/s", 3, t("readout-root-median-speed-def")),
    row("root.p95Speed", root, t("readout-root-p95-speed-label"), metrics.root.p95SpeedMps, "m/s", 3, t("readout-root-p95-speed-def")),
    row("root.maxSpeed", root, t("readout-root-max-speed-label"), metrics.root.maxSpeedMps, "m/s", 3, t("readout-root-max-speed-def")),
    row("root.maxAcceleration", root, t("readout-root-max-acceleration-label"), metrics.root.maxAccelerationMps2, "m/s²", 2, t("readout-root-max-acceleration-def")),
    row("root.maxDeceleration", root, t("readout-root-max-deceleration-label"), metrics.root.maxDecelerationMps2, "m/s²", 2, t("readout-root-max-deceleration-def"), metrics.root.maxDecelerationMps2 === null ? t("readout-root-max-deceleration-note") : undefined),
    row("root.meanAcceleration", root, t("readout-root-mean-acceleration-label"), metrics.root.meanAccelerationMps2, "m/s²", 2, t("readout-root-mean-acceleration-def")),
    row("root.maxYawRate", root, t("readout-root-max-yaw-rate-label"), metrics.root.maxYawRateRadS, "rad/s", 3, t("readout-root-max-yaw-rate-def")),
    row("root.meanYawRate", root, t("readout-root-mean-yaw-rate-label"), metrics.root.meanYawRateRadS, "rad/s", 3, t("readout-root-mean-yaw-rate-def")),
    countRow("contact.leftCount", contact, t("readout-contact-left-count-label"), metrics.contact.leftCount, t("readout-contact-left-count-def")),
    countRow("contact.rightCount", contact, t("readout-contact-right-count-label"), metrics.contact.rightCount, t("readout-contact-right-count-def")),
    row("contact.leftContactTime", contact, t("readout-contact-left-contact-time-label"), metrics.contact.leftContactTimeS, "s", 3, t("readout-contact-left-contact-time-def")),
    row("contact.rightContactTime", contact, t("readout-contact-right-contact-time-label"), metrics.contact.rightContactTimeS, "s", 3, t("readout-contact-right-contact-time-def")),
    percentRow("contact.leftStanceRatio", contact, t("readout-contact-left-stance-ratio-label"), metrics.contact.leftStanceRatio, t("readout-contact-left-stance-ratio-def")),
    percentRow("contact.rightStanceRatio", contact, t("readout-contact-right-stance-ratio-label"), metrics.contact.rightStanceRatio, t("readout-contact-right-stance-ratio-def")),
    percentRow(
      "contact.leftSwingRatio",
      contact,
      t("readout-contact-left-swing-ratio-label"),
      metrics.contact.leftStanceRatio === null ? null : 1 - metrics.contact.leftStanceRatio,
      t("readout-contact-left-swing-ratio-def"),
    ),
    percentRow(
      "contact.rightSwingRatio",
      contact,
      t("readout-contact-right-swing-ratio-label"),
      metrics.contact.rightStanceRatio === null ? null : 1 - metrics.contact.rightStanceRatio,
      t("readout-contact-right-swing-ratio-def"),
    ),
    row("contact.doubleSupport", contact, t("readout-contact-double-support-label"), metrics.contact.doubleSupportS, "s", 3, t("readout-contact-double-support-def")),
    row("contact.flight", contact, t("readout-contact-flight-label"), metrics.contact.flightS, "s", 3, t("readout-contact-flight-def")),
    percentRow("contact.groundedRatio", contact, t("readout-contact-grounded-ratio-label"), metrics.contact.groundedRatio, t("readout-contact-grounded-ratio-def")),
    row("gait.stepFrequency", gait, t("readout-gait-step-frequency-label"), metrics.gait.stepFrequencySpm, stepsPerMinute, 1,
      t("readout-gait-step-frequency-def")),
    row("gait.cycleFrequency", gait, t("readout-gait-cycle-frequency-label"), metrics.gait.cycleFrequencyCpm, cyclesPerMinute, 2,
      t("readout-gait-cycle-frequency-def")),
    row("gait.strideLength", gait, t("readout-gait-stride-length-label"), metrics.gait.strideLengthM, "m", 3,
      t("readout-gait-stride-length-def"),
      metrics.gait.strideLengthM === null ? context.strideNote ?? undefined : context.strideIsEstimate ? t("readout-gait-stride-length-note") : undefined),
    row("gait.stepLength", gait, t("readout-gait-step-length-label"), metrics.gait.stepLengthM, "m", 3,
      t("readout-gait-step-length-def"),
      metrics.gait.stepLengthM === null ? context.strideNote ?? undefined : context.strideIsEstimate ? t("readout-gait-step-length-note") : t("readout-gait-step-length-definition-note")),
    percentRow("gait.stanceRatio", gait, t("readout-gait-stance-ratio-label"), metrics.gait.stanceRatio, t("readout-gait-stance-ratio-def")),
    row("gait.stanceDurationDelta", gait, t("readout-gait-stance-duration-delta-label"), metrics.gait.stanceDurationDeltaS, "s", 3,
      t("readout-gait-stance-duration-delta-def")),
    row("gait.stepLengthDelta", gait, t("readout-gait-step-length-delta-label"), metrics.gait.stepLengthDeltaM, "m", 3,
      t("readout-gait-step-length-delta-def"),
      metrics.gait.stepLengthDeltaM === null ? t("readout-gait-step-length-delta-note") : undefined),
    percentRow("gait.phaseOffset", gait, t("readout-gait-phase-offset-label"), metrics.gait.phaseOffset, t("readout-gait-phase-offset-def")),
    row("foot.maxLift", foot, t("readout-foot-max-lift-label"), metrics.foot.maxFootLiftM, "m", 3, t("readout-foot-max-lift-def")),
    row("foot.contactHeightMean", foot, t("readout-foot-contact-height-mean-label"), metrics.foot.contactHeightMeanM, "m", 3, t("readout-foot-contact-height-mean-def")),
    row("foot.contactHeightP95", foot, t("readout-foot-contact-height-p95-label"), metrics.foot.contactHeightP95M, "m", 3, t("readout-foot-contact-height-p95-def")),
    row("foot.maxSlip", foot, t("readout-foot-max-slip-label"), metrics.foot.maxSlipDistanceM, "m", 3,
      t("readout-foot-max-slip-def"),
      metrics.foot.maxSlipDistanceM === null ? context.slipNote ?? undefined : undefined),
    row("foot.totalSlip", foot, t("readout-foot-total-slip-label"), metrics.foot.totalSlipDistanceM, "m", 3,
      t("readout-foot-total-slip-def"),
      metrics.foot.totalSlipDistanceM === null ? context.slipNote ?? undefined : undefined),
    percentRow("foot.slipRatio", foot, t("readout-foot-slip-ratio-label"), metrics.foot.slipRatio, t("readout-foot-slip-ratio-def"),
      metrics.foot.slipRatio === null ? context.slipNote ?? context.strideNote ?? undefined : undefined),
    row("foot.maxSlipSpeed", foot, t("readout-foot-max-slip-speed-label"), metrics.foot.maxSlipSpeedMps, "m/s", 3,
      t("readout-foot-max-slip-speed-def"),
      metrics.foot.maxSlipSpeedMps === null ? context.slipNote ?? undefined : undefined),
    row("foot.minClearance", foot, t("readout-foot-min-clearance-label"), metrics.foot.minClearanceM, "m", 3,
      t("readout-foot-min-clearance-def"),
      metrics.foot.minClearanceM === null ? t("readout-foot-min-clearance-note") : undefined),
    row("foot.maxContactYaw", foot, t("readout-foot-max-contact-yaw-label"), metrics.foot.maxContactYawDeg, "°", 1,
      t("readout-foot-max-contact-yaw-def"),
      metrics.foot.maxContactYawDeg === null ? t("readout-foot-max-contact-yaw-note") : undefined),
    row("foot.maxContactYawRate", foot, t("readout-foot-max-contact-yaw-rate-label"), metrics.foot.maxContactYawRateDegS, "°/s", 1,
      t("readout-foot-max-contact-yaw-rate-def"),
      metrics.foot.maxContactYawRateDegS === null ? t("readout-foot-max-contact-yaw-rate-note") : undefined),
    row("com.heightMin", com, t("readout-com-height-min-label"), metrics.com.heightMinM, "m", 3, t("readout-com-height-min-def")),
    row("com.heightMax", com, t("readout-com-height-max-label"), metrics.com.heightMaxM, "m", 3, t("readout-com-height-max-def")),
    row("com.heightMean", com, t("readout-com-height-mean-label"), metrics.com.heightMeanM, "m", 3, t("readout-com-height-mean-def")),
    row("com.maxAcceleration", com, t("readout-com-max-acceleration-label"), metrics.com.maxAccelerationMps2, "m/s²", 2,
      t("readout-com-max-acceleration-def")),
    percentRow("com.outsideSupport", com, t("readout-com-outside-support-label"), metrics.com.outsideSupportRatio,
      t("readout-com-outside-support-def"),
      metrics.com.outsideSupportRatio === null ? context.supportNote ?? undefined : undefined),
    row("force.maxVerticalGrf", force, t("readout-force-max-vertical-grf-label"), metrics.force.maxVerticalGrfN, "N", 1,
      t("readout-force-max-vertical-grf-def", { note: context.forceNote }), context.forceNote),
    row("force.meanVerticalGrf", force, t("readout-force-mean-vertical-grf-label"), metrics.force.meanVerticalGrfN, "N", 1,
      t("readout-force-mean-vertical-grf-def", { note: context.forceNote }), context.forceNote),
    row("force.maxResultantGrf", force, t("readout-force-max-resultant-grf-label"), metrics.force.maxResultantGrfN, "N", 1,
      t("readout-force-max-resultant-grf-def", { note: context.forceNote }), context.forceNote),
    row("force.maxFrictionRequired", force, t("readout-force-max-friction-required-label"), metrics.force.maxFrictionRequired, "", 3,
      t("readout-force-max-friction-required-def", { note: context.forceNote }), context.forceNote),
    row("force.meanFrictionRequired", force, t("readout-force-mean-friction-required-label"), metrics.force.meanFrictionRequired, "", 3,
      t("readout-force-mean-friction-required-def", { note: context.forceNote }), context.forceNote),
    row("force.maxFrictionRequiredGrounded", force, t("readout-force-max-friction-required-grounded-label"), metrics.force.maxFrictionRequiredGrounded, "", 3,
      t("readout-force-max-friction-required-grounded-def", { note: context.forceNote }), context.forceNote),
    {
      id: "jump.detected",
      group: jump,
      label: t("readout-jump-detected-label"),
      display: metrics.jump.detected ? t("readout-jump-detected-yes") : t("readout-jump-detected-no"),
      value: metrics.jump.detected ? 1 : 0,
      unit: "",
      definition: t("readout-jump-detected-def"),
      ...(metrics.jump.detected ? {} : { note: context.jumpNote ?? t("readout-jump-detected-note") }),
    },
    row("jump.takeoffTime", jump, t("readout-jump-takeoff-time-label"), metrics.jump.takeoffTimeS, "s", 3,
      t("readout-jump-takeoff-time-def"),
      metrics.jump.takeoffTimeS === null ? context.jumpNote ?? undefined : undefined),
    row("jump.landTime", jump, t("readout-jump-land-time-label"), metrics.jump.landTimeS, "s", 3,
      t("readout-jump-land-time-def"),
      metrics.jump.landTimeS === null ? context.jumpNote ?? undefined : undefined),
    row("jump.flightTime", jump, t("readout-jump-flight-time-label"), metrics.jump.flightTimeS, "s", 3,
      t("readout-jump-flight-time-def"),
      metrics.jump.flightTimeS === null ? context.jumpNote ?? undefined : undefined),
    row("jump.peakComHeight", jump, t("readout-jump-peak-com-height-label"), metrics.jump.peakComHeightM, "m", 3,
      t("readout-jump-peak-com-height-def"),
      metrics.jump.peakComHeightM === null ? context.jumpNote ?? undefined : undefined),
    row("jump.height", jump, t("readout-jump-height-label"), metrics.jump.jumpHeightM, "m", 3,
      t("readout-jump-height-def"),
      metrics.jump.jumpHeightM === null ? context.jumpNote ?? undefined : t("readout-jump-height-note")),
    row("jump.takeoffSpeed", jump, t("readout-jump-takeoff-speed-label"), metrics.jump.takeoffSpeedMps, "m/s", 3,
      t("readout-jump-takeoff-speed-def"),
      metrics.jump.takeoffSpeedMps === null ? context.jumpNote ?? undefined : t("readout-jump-takeoff-speed-note")),
  );

  return rows;
}
