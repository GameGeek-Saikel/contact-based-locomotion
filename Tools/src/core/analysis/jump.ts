/**
 * Jump identification. A jump is a maximal airborne run of at least 0.12 s during which the
 * center of mass rises by at least 0.10 m and the clip shows the landing again.
 */

import type { JumpMetrics } from "../../types/analysis";

/** Minimum airborne time that can be a jump, s. */
export const MIN_AIRBORNE_S = 0.12;
/** Minimum center-of-mass rise that can be a jump, m. */
export const MIN_COM_RISE_M = 0.1;

/** Input of the jump detector. */
export interface JumpDetectInput {
  times: Float32Array;
  /** COM world position, packed 3 floats per sample. */
  comPosition: Float32Array;
  /** 1 while at least one foot is grounded. */
  grounded: Uint8Array;
  gravityMps2: number;
}

/** Empty jump metrics used when nothing qualifies. */
export function noJumpMetrics(): JumpMetrics {
  return {
    detected: false,
    takeoffTimeS: null,
    landTimeS: null,
    flightTimeS: null,
    peakComHeightM: null,
    jumpHeightM: null,
    takeoffSpeedMps: null,
  };
}

/** Identify the highest jump in the clip. Returns all-null metrics when none qualifies. */
export function detectJump(input: JumpDetectInput): JumpMetrics {
  const count = Math.min(input.times.length, input.grounded.length);
  if (count < 3) return noJumpMetrics();
  const gravity = Number.isFinite(input.gravityMps2) && input.gravityMps2 > 0 ? input.gravityMps2 : 9.81;
  let best: { start: number; end: number; rise: number } | null = null;
  let index = 0;
  while (index < count) {
    if (input.grounded[index] === 1) {
      index += 1;
      continue;
    }
    let end = index;
    while (end + 1 < count && input.grounded[end + 1] !== 1) end += 1;
    const hasLanding = end + 1 < count;
    const flightTime = (input.times[end] ?? 0) - (input.times[index] ?? 0);
    if (hasLanding && flightTime >= MIN_AIRBORNE_S) {
      const takeoffBase = (index > 0 ? index - 1 : index) * 3;
      const takeoffHeight = input.comPosition[takeoffBase + 2] ?? 0;
      let peak = Number.NEGATIVE_INFINITY;
      for (let sample = index; sample <= end; sample += 1) {
        const height = input.comPosition[sample * 3 + 2] ?? 0;
        if (height > peak) peak = height;
      }
      const rise = peak - takeoffHeight;
      if (Number.isFinite(rise) && rise >= MIN_COM_RISE_M) {
        if (best === null || rise > best.rise || (rise === best.rise && flightTime > (input.times[best.end] ?? 0) - (input.times[best.start] ?? 0))) {
          best = { start: index, end, rise };
        }
      }
    }
    index = end + 1;
  }
  if (best === null) return noJumpMetrics();
  const takeoffTime = input.times[best.start] ?? 0;
  const landTime = input.times[best.end] ?? 0;
  const flightTime = landTime - takeoffTime;
  let peakComHeight = Number.NEGATIVE_INFINITY;
  for (let sample = best.start; sample <= best.end; sample += 1) {
    const height = input.comPosition[sample * 3 + 2] ?? 0;
    if (height > peakComHeight) peakComHeight = height;
  }
  return {
    detected: true,
    takeoffTimeS: takeoffTime,
    landTimeS: landTime,
    flightTimeS: flightTime,
    peakComHeightM: peakComHeight,
    jumpHeightM: best.rise,
    takeoffSpeedMps: (gravity * flightTime) / 2,
  };
}
