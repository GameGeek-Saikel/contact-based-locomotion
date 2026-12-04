/** Aggregate analysis metrics from the sample series and the contact intervals. */

import type {
  AnalysisSeries,
  ComMetrics,
  ContactInterval,
  ContactMetrics,
  FootMetrics,
  RootMetrics,
} from "../../types/analysis";
import { FEET } from "../../types/common";
import { computeComHeight } from "./com";
import { summarizeContactFlags } from "./contact";
import { horizontalMagnitudeAt, horizontalDirectionBetween, vectorMagnitudeAt } from "./signal";
import { mean, maxValue, median, minValue, percentile } from "./stats";

/** Horizontal speed per sample, m/s. */
export function rootSpeedSeries(series: AnalysisSeries): Float32Array {
  const count = series.sampleCount;
  const speeds = new Float32Array(count);
  for (let index = 0; index < count; index += 1) speeds[index] = horizontalMagnitudeAt(series.rootVelocity, index);
  return speeds;
}

/** Root-motion metrics. Speeds use the horizontal root velocity. */
export function computeRootMetrics(series: AnalysisSeries): RootMetrics {
  const count = series.sampleCount;
  const speeds = rootSpeedSeries(series);
  const travelDirection =
    count >= 2 ? horizontalDirectionBetween(series.rootPosition, 0, series.rootPosition, count - 1) : null;
  const displacement =
    count >= 2
      ? Math.hypot(
          (series.rootPosition[(count - 1) * 3] ?? 0) - (series.rootPosition[0] ?? 0),
          (series.rootPosition[(count - 1) * 3 + 1] ?? 0) - (series.rootPosition[1] ?? 0),
        )
      : null;

  let maxSignedAcceleration: number | null = null;
  let minSignedAcceleration: number | null = null;
  const horizontalAccelerations: number[] = [];
  for (let index = 0; index < count; index += 1) {
    const base = index * 3;
    const ax = series.rootAcceleration[base] ?? 0;
    const ay = series.rootAcceleration[base + 1] ?? 0;
    const magnitude = Math.hypot(ax, ay);
    horizontalAccelerations.push(magnitude);
    if (travelDirection !== null) {
      const signed = ax * travelDirection[0] + ay * travelDirection[1];
      if (maxSignedAcceleration === null || signed > maxSignedAcceleration) maxSignedAcceleration = signed;
      if (minSignedAcceleration === null || signed < minSignedAcceleration) minSignedAcceleration = signed;
    }
  }
  const maxAccelerationMps2 =
    count === 0
      ? null
      : travelDirection !== null
        ? Math.max(0, maxSignedAcceleration ?? 0)
        : maxValue(horizontalAccelerations);
  const maxDecelerationMps2 =
    travelDirection !== null && count > 0 ? Math.max(0, -(minSignedAcceleration ?? 0)) : null;

  let maxYawRate = 0;
  let yawTotal = 0;
  for (let index = 0; index < series.rootYawRate.length; index += 1) {
    const value = Math.abs(series.rootYawRate[index] ?? 0);
    if (value > maxYawRate) maxYawRate = value;
    yawTotal += value;
  }

  return {
    horizontalDisplacementM: displacement,
    forwardDisplacementM: travelDirection === null ? null : displacement,
    meanSpeedMps: count >= 2 ? mean(speeds) : null,
    medianSpeedMps: count >= 2 ? median(speeds) : null,
    p95SpeedMps: count >= 2 ? percentile(speeds, 95) : null,
    maxSpeedMps: count >= 2 ? maxValue(speeds) : null,
    maxAccelerationMps2,
    maxDecelerationMps2,
    meanAccelerationMps2: count === 0 ? null : mean(horizontalAccelerations),
    maxYawRateRadS: count === 0 ? null : maxYawRate,
    meanYawRateRadS: count === 0 ? null : yawTotal / count,
    travelDirection,
  };
}

/** Contact and stance metrics from the contact flags and intervals. */
export function computeContactMetrics(
  series: AnalysisSeries,
  contacts: readonly ContactInterval[],
  durationS: number,
): ContactMetrics {
  let leftCount = 0;
  let rightCount = 0;
  let leftTime = 0;
  let rightTime = 0;
  for (const contact of contacts) {
    // A loop-wrapped stance is one plant even though its two fragments sit at opposite ends of
    // the clip. Count it once, but keep the total contact time from both fragments.
    const logical = contact.loopWrapContinuation !== true;
    if (contact.foot === "left") {
      if (logical) leftCount += 1;
      leftTime += contact.durationS;
    } else {
      if (logical) rightCount += 1;
      rightTime += contact.durationS;
    }
  }
  const dt = series.sampleCount >= 2 ? 1 / series.sampleRate : 0;
  const summary = summarizeContactFlags(series.feet.left.contact, series.feet.right.contact, dt);
  return {
    leftCount,
    rightCount,
    leftContactTimeS: leftTime,
    rightContactTimeS: rightTime,
    leftStanceRatio: durationS > 0 ? leftTime / durationS : null,
    rightStanceRatio: durationS > 0 ? rightTime / durationS : null,
    doubleSupportS: summary.doubleSupportS,
    flightS: summary.flightS,
    groundedRatio: summary.groundedRatio,
  };
}

/**
 * Foot metrics: lift, contact heights, slip, and swing clearance.
 *
 * The swing clearance ignores the samples that are still inside the contact height threshold:
 * a foot starts and ends every swing at ground level, so the plain swing minimum would always
 * be about zero. The value is therefore the minimum height reached after the sole has cleared
 * the contact threshold; zero means the foot never clears it (dragging).
 */
export function computeFootMetrics(
  series: AnalysisSeries,
  contacts: readonly ContactInterval[],
  strideLengthM: number | null,
  slipAvailable: boolean,
  /** Height at or below which a sample still counts as touching, per foot, m. */
  contactEnterHeightM: Record<"left" | "right", number>,
): FootMetrics {
  const count = series.sampleCount;
  let maxLift: number | null = null;
  let minClearance: number | null = null;
  let swingSamples = 0;
  const contactHeights: number[] = [];
  for (const foot of FEET) {
    const footSeries = series.feet[foot];
    const clearHeight = contactEnterHeightM[foot];
    for (let index = 0; index < count; index += 1) {
      const height = footSeries.height[index] ?? 0;
      if (maxLift === null || height > maxLift) maxLift = height;
      if (footSeries.contact[index] === 1) {
        contactHeights.push(height);
      } else {
        swingSamples += 1;
        if (height > clearHeight && (minClearance === null || height < minClearance)) minClearance = height;
      }
    }
  }
  if (minClearance === null) minClearance = swingSamples > 0 ? 0 : null;

  let maxSlip: number | null = null;
  let totalSlip: number | null = null;
  let maxSlipSpeed: number | null = null;
  if (slipAvailable && contacts.length > 0) {
    let total = 0;
    for (const contact of contacts) {
      if (maxSlip === null || contact.slipDistanceM > maxSlip) maxSlip = contact.slipDistanceM;
      if (maxSlipSpeed === null || contact.maxSlipSpeedMps > maxSlipSpeed) maxSlipSpeed = contact.maxSlipSpeedMps;
      total += contact.slipDistanceM;
    }
    totalSlip = total;
  }

  const slipRatio =
    totalSlip !== null && strideLengthM !== null && strideLengthM > 1e-6 ? totalSlip / strideLengthM : null;

  let maxYawDeg: number | null = null;
  let maxYawRateDegS: number | null = null;
  for (const contact of contacts) {
    if (contact.yawRad !== undefined) {
      const value = (Math.abs(contact.yawRad) * 180) / Math.PI;
      if (maxYawDeg === null || value > maxYawDeg) maxYawDeg = value;
    }
    if (contact.yawRateRadS !== undefined) {
      const value = (Math.abs(contact.yawRateRadS) * 180) / Math.PI;
      if (maxYawRateDegS === null || value > maxYawRateDegS) maxYawRateDegS = value;
    }
  }

  return {
    maxFootLiftM: maxLift,
    contactHeightMeanM: mean(contactHeights),
    contactHeightP95M: percentile(contactHeights, 95),
    maxSlipDistanceM: maxSlip,
    totalSlipDistanceM: totalSlip,
    slipRatio,
    maxSlipSpeedMps: maxSlipSpeed,
    minClearanceM: minClearance,
    maxContactYawDeg: maxYawDeg,
    maxContactYawRateDegS: maxYawRateDegS,
  };
}

/** Center-of-mass metrics. */
export function computeComMetrics(series: AnalysisSeries, outsideSupportRatio: number | null): ComMetrics {
  const height = computeComHeight(series.comPosition);
  let maxAcceleration: number | null = null;
  const count = series.sampleCount;
  for (let index = 0; index < count; index += 1) {
    const magnitude = vectorMagnitudeAt(series.comAcceleration, index);
    if (maxAcceleration === null || magnitude > maxAcceleration) maxAcceleration = magnitude;
  }
  return {
    heightMinM: height.minM,
    heightMaxM: height.maxM,
    heightMeanM: height.meanM,
    maxAccelerationMps2: maxAcceleration,
    outsideSupportRatio,
  };
}

/** Smallest height across all samples, used by penetration warnings. Null without samples. */
export function minimumSoleHeight(series: AnalysisSeries): { heightM: number | null; index: number; foot: "left" | "right" | null } {
  let result: { heightM: number | null; index: number; foot: "left" | "right" | null } = {
    heightM: null,
    index: 0,
    foot: null,
  };
  for (const foot of FEET) {
    const heights = series.feet[foot].height;
    const minimum = minValue(heights);
    if (minimum === null) continue;
    if (result.heightM === null || minimum < result.heightM) {
      let index = 0;
      for (let sample = 0; sample < heights.length; sample += 1) {
        if ((heights[sample] ?? 0) === minimum) {
          index = sample;
          break;
        }
      }
      result = { heightM: minimum, index, foot };
    }
  }
  return result;
}
