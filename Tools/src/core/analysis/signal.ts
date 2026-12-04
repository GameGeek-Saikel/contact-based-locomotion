/** Signal processing helpers for uniformly sampled series. All functions are pure. */

import { clampRange } from "./stats";

/** Radius of a centered box filter with `window` samples; always at least 0. */
function windowRadius(window: number): number {
  if (!Number.isFinite(window)) return 0;
  return Math.max(0, Math.floor((Math.trunc(window) - 1) / 2));
}

/** Moving average of a scalar series. Edges replicate the nearest sample. */
export function smoothScalar(values: Float32Array, window: number): Float32Array {
  const radius = windowRadius(window);
  const count = values.length;
  const result = new Float32Array(count);
  if (count === 0) return result;
  if (radius === 0) {
    result.set(values);
    return result;
  }
  for (let index = 0; index < count; index += 1) {
    let total = 0;
    for (let offset = -radius; offset <= radius; offset += 1) {
      total += values[clampRange(index + offset, 0, count - 1)] ?? 0;
    }
    result[index] = total / (radius * 2 + 1);
  }
  return result;
}

/** Moving average of a packed 3-float vector series. Edges replicate the nearest sample. */
export function smoothVec3(values: Float32Array, window: number): Float32Array {
  const radius = windowRadius(window);
  const count = Math.floor(values.length / 3);
  const result = new Float32Array(count * 3);
  if (count === 0) return result;
  if (radius === 0) {
    result.set(values.subarray(0, count * 3));
    return result;
  }
  const divisor = radius * 2 + 1;
  for (let index = 0; index < count; index += 1) {
    let x = 0;
    let y = 0;
    let z = 0;
    for (let offset = -radius; offset <= radius; offset += 1) {
      const sample = clampRange(index + offset, 0, count - 1) * 3;
      x += values[sample] ?? 0;
      y += values[sample + 1] ?? 0;
      z += values[sample + 2] ?? 0;
    }
    const base = index * 3;
    result[base] = x / divisor;
    result[base + 1] = y / divisor;
    result[base + 2] = z / divisor;
  }
  return result;
}

/** Central-difference derivative of a packed 3-float series. Ends use one-sided differences. */
export function derivativeVec3(values: Float32Array, dt: number): Float32Array {
  const count = Math.floor(values.length / 3);
  const result = new Float32Array(count * 3);
  if (count === 0) return result;
  const step = Number.isFinite(dt) && dt > 0 ? dt : 1;
  for (let index = 0; index < count; index += 1) {
    const before = Math.max(0, index - 1);
    const after = Math.min(count - 1, index + 1);
    const span = (after - before) * step;
    const base = index * 3;
    const beforeBase = before * 3;
    const afterBase = after * 3;
    result[base] = span === 0 ? 0 : ((values[afterBase] ?? 0) - (values[beforeBase] ?? 0)) / span;
    result[base + 1] = span === 0 ? 0 : ((values[afterBase + 1] ?? 0) - (values[beforeBase + 1] ?? 0)) / span;
    result[base + 2] = span === 0 ? 0 : ((values[afterBase + 2] ?? 0) - (values[beforeBase + 2] ?? 0)) / span;
  }
  return result;
}

/** Central-difference derivative of a scalar series. Ends use one-sided differences. */
export function derivativeScalar(values: Float32Array, dt: number): Float32Array {
  const count = values.length;
  const result = new Float32Array(count);
  const step = Number.isFinite(dt) && dt > 0 ? dt : 1;
  for (let index = 0; index < count; index += 1) {
    const before = Math.max(0, index - 1);
    const after = Math.min(count - 1, index + 1);
    const span = (after - before) * step;
    result[index] = span === 0 ? 0 : ((values[after] ?? 0) - (values[before] ?? 0)) / span;
  }
  return result;
}

/** Wrap an angle into [-PI, PI]. */
export function wrapAngle(angle: number): number {
  if (!Number.isFinite(angle)) return 0;
  let wrapped = angle % (Math.PI * 2);
  if (wrapped > Math.PI) wrapped -= Math.PI * 2;
  if (wrapped < -Math.PI) wrapped += Math.PI * 2;
  return wrapped;
}

/** Derivative of an angle series in radians per second, unwrapped across the ±PI seam. */
export function derivativeAngle(values: Float32Array, dt: number): Float32Array {
  const count = values.length;
  const result = new Float32Array(count);
  const step = Number.isFinite(dt) && dt > 0 ? dt : 1;
  for (let index = 0; index < count; index += 1) {
    const before = Math.max(0, index - 1);
    const after = Math.min(count - 1, index + 1);
    const span = (after - before) * step;
    const delta = wrapAngle((values[after] ?? 0) - (values[before] ?? 0));
    result[index] = span === 0 ? 0 : delta / span;
  }
  return result;
}

/**
 * Velocity and acceleration of a packed 3-float position series.
 * Central differences are followed by the moving average to suppress sampling noise.
 */
export function computeKinematics(
  positions: Float32Array,
  dt: number,
  smoothingFrames: number,
): { velocity: Float32Array; acceleration: Float32Array } {
  const velocity = smoothVec3(derivativeVec3(positions, dt), smoothingFrames);
  const acceleration = smoothVec3(derivativeVec3(velocity, dt), smoothingFrames);
  return { velocity, acceleration };
}

/** Magnitude of the horizontal (XY) part of a packed 3-float vector at `index`. */
export function horizontalMagnitudeAt(values: Float32Array, index: number): number {
  const base = index * 3;
  return Math.hypot(values[base] ?? 0, values[base + 1] ?? 0);
}

/** Magnitude of a packed 3-float vector at `index`. */
export function vectorMagnitudeAt(values: Float32Array, index: number): number {
  const base = index * 3;
  return Math.hypot(values[base] ?? 0, values[base + 1] ?? 0, values[base + 2] ?? 0);
}

/** Horizontal (XY) distance between packed samples of two position series. */
export function horizontalDistanceAt(
  first: Float32Array,
  firstIndex: number,
  second: Float32Array,
  secondIndex: number,
): number {
  const firstBase = firstIndex * 3;
  const secondBase = secondIndex * 3;
  return Math.hypot(
    (first[firstBase] ?? 0) - (second[secondBase] ?? 0),
    (first[firstBase + 1] ?? 0) - (second[secondBase + 1] ?? 0),
  );
}

/** Unit horizontal direction between packed samples, or null for a zero displacement. */
export function horizontalDirectionBetween(
  first: Float32Array,
  firstIndex: number,
  second: Float32Array,
  secondIndex: number,
): [number, number] | null {
  const firstBase = firstIndex * 3;
  const secondBase = secondIndex * 3;
  const dx = (second[secondBase] ?? 0) - (first[firstBase] ?? 0);
  const dy = (second[secondBase + 1] ?? 0) - (first[firstBase + 1] ?? 0);
  const length = Math.hypot(dx, dy);
  if (!(length > 1e-9)) return null;
  return [dx / length, dy / length];
}

/** True when every component of every packed sample is finite. */
export function isFiniteSeries(values: Float32Array): boolean {
  for (let index = 0; index < values.length; index += 1) {
    const value = values[index];
    if (value === undefined || !Number.isFinite(value)) return false;
  }
  return true;
}
