/** Pure series preparation for the analysis chart. */

import type { AnalysisResult } from "../../types/analysis";
import type { Foot } from "../../types/common";
import type { AnimationProfile } from "../../types/profile";
import { buildPreviewDriveTrack } from "../../core/simulation/drivePreview";
import type { PreviewDriveTrack } from "../../core/simulation/drivePreview";

/** Scalars the chart draws, one value per analysis sample. */
export interface ChartSeries {
  sampleCount: number;
  times: Float32Array;
  /** Horizontal speed magnitude, m/s. */
  rootSpeed: Float32Array;
  /** Horizontal acceleration magnitude, m/s². */
  rootAccel: Float32Array;
  /**
   * Which motion the speed and acceleration curves describe. `root` is the analyzed root bone,
   * used for root-motion clips. `cbl` is the body motion replayed from the authored rows, used
   * when an in-place root bone would otherwise report zero.
   */
  speedSource: "root" | "cbl";
  /** Sole height above the world ground plane, m. */
  footHeight: Record<Foot, Float32Array>;
  /** Required friction coefficient, unitless; non-finite samples are gaps. */
  friction: Float32Array;
}

/** Profile values the CBL replay needs to resolve the body track. */
export interface ChartMotionInput {
  animation: AnimationProfile | null;
  massKg: number;
  tickRateHz: number;
}

/** Horizontal magnitude of a packed three-component vector; vertical motion is not speed. */
function horizontalMagnitude(source: Float32Array, index: number): number {
  const offset = index * 3;
  const x = source[offset] ?? 0;
  const y = source[offset + 1] ?? 0;
  const value = Math.hypot(x, y);
  return Number.isFinite(value) ? value : Number.NaN;
}

/** Moving average with edge replication; keeps a differentiated track readable. */
function smooth(values: Float32Array, window: number): Float32Array {
  if (!(window > 1) || values.length < 3) return values;
  const half = Math.floor(window / 2);
  const result = new Float32Array(values.length);
  for (let index = 0; index < values.length; index += 1) {
    let sum = 0;
    let count = 0;
    for (let offset = -half; offset <= half; offset += 1) {
      const sample = values[Math.max(0, Math.min(values.length - 1, index + offset))];
      if (sample === undefined || !Number.isFinite(sample)) continue;
      sum += sample;
      count += 1;
    }
    result[index] = count > 0 ? sum / count : Number.NaN;
  }
  return result;
}

/** Interpolate the track velocity at one time; the drive track is sampled on a tick grid. */
function trackVelocityAt(track: PreviewDriveTrack, time: number): [number, number] {
  const count = track.sampleCount;
  if (count < 2) return [0, 0];
  let low = 0;
  let high = count - 1;
  while (low < high) {
    const middle = Math.floor((low + high) / 2);
    if ((track.times[middle] ?? 0) < time) low = middle + 1;
    else high = middle;
  }
  const after = low;
  const before = Math.max(0, after - 1);
  const beforeTime = track.times[before] ?? 0;
  const afterTime = track.times[after] ?? beforeTime;
  const span = afterTime - beforeTime;
  const ratio = span > 1e-9 ? Math.min(1, Math.max(0, (time - beforeTime) / span)) : 0;
  return [
    (track.velocity[before * 2] ?? 0) + ((track.velocity[after * 2] ?? 0) - (track.velocity[before * 2] ?? 0)) * ratio,
    (track.velocity[before * 2 + 1] ?? 0) + ((track.velocity[after * 2 + 1] ?? 0) - (track.velocity[before * 2 + 1] ?? 0)) * ratio,
  ];
}

/**
 * Body speed and acceleration of one CBL replay track, in world XY.
 *
 * The drive track runs on its own tick grid, so an optional target time grid resamples it to the
 * analysis samples the chart draws. Without it the track's own times are used.
 */
export function bodyTrackSeries(
  track: PreviewDriveTrack,
  targetTimes?: Float32Array,
): { speed: Float32Array; accel: Float32Array } {
  const times = targetTimes ?? track.times.subarray(0, track.sampleCount);
  const count = times.length;
  const speed = new Float32Array(count);
  const velocityX = new Float32Array(count);
  const velocityY = new Float32Array(count);
  for (let index = 0; index < count; index += 1) {
    const [vx, vy] = trackVelocityAt(track, times[index] ?? 0);
    velocityX[index] = vx;
    velocityY[index] = vy;
    speed[index] = Math.hypot(vx, vy);
  }
  const accel = new Float32Array(count);
  for (let index = 0; index < count; index += 1) {
    const before = Math.max(0, index - 1);
    const after = Math.min(count - 1, index + 1);
    const span = (times[after] ?? 0) - (times[before] ?? 0);
    if (!(span > 0)) continue;
    const ax = ((velocityX[after] ?? 0) - (velocityX[before] ?? 0)) / span;
    const ay = ((velocityY[after] ?? 0) - (velocityY[before] ?? 0)) / span;
    accel[index] = Math.hypot(ax, ay);
  }
  return { speed, accel: smooth(accel, 5) };
}

/** Build the per-sample scalars from an analysis result. */
export function buildChartSeries(result: AnalysisResult, motion?: ChartMotionInput): ChartSeries {
  const series = result.series;
  const count = series.sampleCount;
  const rootSpeed = new Float32Array(count);
  const rootAccel = new Float32Array(count);
  for (let index = 0; index < count; index += 1) {
    rootSpeed[index] = horizontalMagnitude(series.rootVelocity, index);
    rootAccel[index] = horizontalMagnitude(series.rootAcceleration, index);
  }
  let speedSource: ChartSeries["speedSource"] = "root";
  let speed: Float32Array<ArrayBufferLike> = rootSpeed;
  let accel: Float32Array<ArrayBufferLike> = rootAccel;
  // An in-place clip never moves its root bone. The CBL replay still moves the body, and that
  // kernel-solved motion is what the preview shows and what the designer needs on these pages.
  if (result.rootMotionDetected === "in-place" && motion !== undefined && motion.animation !== null) {
    const track = buildPreviewDriveTrack({
      analysis: result,
      animation: motion.animation,
      mass: motion.massKg,
      tickRateHz: motion.tickRateHz,
      periodic: true,
    });
    if (track !== null) {
      const body = bodyTrackSeries(track, series.times);
      speedSource = "cbl";
      speed = body.speed;
      accel = body.accel;
    }
  }
  return {
    sampleCount: count,
    times: series.times,
    rootSpeed: speed,
    rootAccel: accel,
    speedSource,
    footHeight: { left: series.feet.left.height, right: series.feet.right.height },
    friction: series.frictionRequired,
  };
}

/** Largest finite value, used for the vertical scale. */
export function seriesMax(values: Float32Array): number {
  let max = 0;
  for (let index = 0; index < values.length; index += 1) {
    const value = values[index];
    if (value !== undefined && Number.isFinite(value) && value > max) max = value;
  }
  return max;
}

/** Round a scale up to a readable axis maximum (1, 2, 5 times a power of ten). */
export function niceAxisMax(value: number, fallback: number): number {
  if (!Number.isFinite(value) || value <= fallback * 0.05) return fallback;
  const exponent = Math.floor(Math.log10(value));
  const base = 10 ** exponent;
  const normalized = value / base;
  const step = normalized <= 1.05 ? 1 : normalized <= 2.1 ? 2 : normalized <= 5.2 ? 5 : 10;
  return step * base;
}

/** Nearest sample index for a time in seconds. */
export function indexAtTime(times: Float32Array, time: number): number {
  if (times.length === 0) return 0;
  let low = 0;
  let high = times.length - 1;
  while (low < high) {
    const middle = Math.floor((low + high) / 2);
    const value = times[middle] ?? 0;
    if (value < time) low = middle + 1;
    else high = middle;
  }
  const previous = Math.max(0, low - 1);
  const current = times[low] ?? 0;
  const before = times[previous] ?? 0;
  return Math.abs(current - time) <= Math.abs(before - time) ? low : previous;
}
