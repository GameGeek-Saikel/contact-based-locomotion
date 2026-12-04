import type { Foot, Vec3 } from "../../types/common";
import type { AnalysisResult, AnalysisSeries, ContactInterval } from "../../types/analysis";

/** Clamp an index into the series range. */
export function clampIndex(series: AnalysisSeries, index: number): number {
  if (series.sampleCount <= 0) return 0;
  return Math.min(series.sampleCount - 1, Math.max(0, Math.trunc(index)));
}

/** Sample index at or before a time, clamped to the series range. */
export function indexAtTime(series: AnalysisSeries, time: number): number {
  const raw = time * series.sampleRate;
  return clampIndex(series, Math.round(raw));
}

/** Read a packed 3-float vector. */
export function readVec3(array: Float32Array, index: number): Vec3 {
  const base = index * 3;
  return [array[base] ?? 0, array[base + 1] ?? 0, array[base + 2] ?? 0];
}

/** Split a scalar [min, max] pair from a packed array, safe on empty arrays. */
export function readScalar(array: Float32Array, index: number): number {
  return array[index] ?? 0;
}

/** Linear interpolation of a packed 3-float series at an arbitrary time. */
export function interpolateVec3(array: Float32Array, series: AnalysisSeries, time: number): Vec3 {
  const count = series.sampleCount;
  if (count === 0) return [0, 0, 0];
  const raw = time * series.sampleRate;
  const lower = clampIndex(series, Math.floor(raw));
  const upper = clampIndex(series, lower + 1);
  const t = Math.min(1, Math.max(0, raw - lower));
  const a = readVec3(array, lower);
  const b = readVec3(array, upper);
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}

/** Linear interpolation of a scalar series at an arbitrary time. */
export function interpolateScalar(array: Float32Array, series: AnalysisSeries, time: number): number {
  const count = series.sampleCount;
  if (count === 0) return 0;
  const raw = time * series.sampleRate;
  const lower = clampIndex(series, Math.floor(raw));
  const upper = clampIndex(series, lower + 1);
  const t = Math.min(1, Math.max(0, raw - lower));
  const a = readScalar(array, lower);
  const b = readScalar(array, upper);
  return a + (b - a) * t;
}

/** True when the given foot is in contact at the given time. */
export function isFootInContact(result: AnalysisResult, foot: Foot, time: number): boolean {
  const index = indexAtTime(result.series, time);
  return result.series.feet[foot].contact[index] === 1;
}

/** Feet that are in contact at the given time. */
export function contactingFeet(result: AnalysisResult, time: number): Foot[] {
  const feet: Foot[] = [];
  if (isFootInContact(result, "left", time)) feet.push("left");
  if (isFootInContact(result, "right", time)) feet.push("right");
  return feet;
}

/** Contact interval that contains a time for one foot, if any. */
export function contactAt(result: AnalysisResult, foot: Foot, time: number): ContactInterval | null {
  for (const interval of result.contacts) {
    if (interval.foot !== foot) continue;
    if (time >= interval.startTime && time <= interval.endTime) return interval;
  }
  return null;
}

/** Time of a sample index, seconds. */
export function timeAt(series: AnalysisSeries, index: number): number {
  return clampIndex(series, index) / series.sampleRate;
}

/** Largest value in a packed 3-float array of vector magnitudes. */
export function maxVectorMagnitude(array: Float32Array): number {
  let max = 0;
  for (let index = 0; index + 2 < array.length; index += 3) {
    const x = array[index] ?? 0;
    const y = array[index + 1] ?? 0;
    const z = array[index + 2] ?? 0;
    const magnitude = Math.hypot(x, y, z);
    if (magnitude > max) max = magnitude;
  }
  return max;
}
