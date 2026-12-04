/** Center-of-mass estimation. The COM is a weighted average of bone world positions. */

import type { Vec3 } from "../../types/common";
import { computeKinematics } from "./signal";

/** One bone position with its COM weight. Weights need not sum to 1. */
export interface WeightedPoint {
  x: number;
  y: number;
  z: number;
  weight: number;
}

/** A weighted bone position series, packed 3 floats per sample. */
export interface WeightedPointSeries {
  weight: number;
  positions: Float32Array;
}

/**
 * Weighted mean of the bone points, renormalized by the sum of the weights.
 * Returns `fallback` when no positive weight exists.
 */
export function weightedMeanPoint(points: readonly WeightedPoint[], fallback: Vec3): Vec3 {
  let totalWeight = 0;
  let x = 0;
  let y = 0;
  let z = 0;
  for (const point of points) {
    if (!(point.weight > 0) || !Number.isFinite(point.weight)) continue;
    totalWeight += point.weight;
    x += point.x * point.weight;
    y += point.y * point.weight;
    z += point.z * point.weight;
  }
  if (!(totalWeight > 0)) return [fallback[0], fallback[1], fallback[2]];
  return [x / totalWeight, y / totalWeight, z / totalWeight];
}

/** Weighted mean of several packed position series, renormalized over the available weights. */
export function computeComSeries(
  segments: readonly WeightedPointSeries[],
  sampleCount: number,
): Float32Array {
  const com = new Float32Array(sampleCount * 3);
  let totalWeight = 0;
  for (const segment of segments) {
    if (!(segment.weight > 0) || !Number.isFinite(segment.weight)) continue;
    if (segment.positions.length < sampleCount * 3) continue;
    totalWeight += segment.weight;
  }
  if (!(totalWeight > 0)) return com;
  for (let index = 0; index < sampleCount; index += 1) {
    const base = index * 3;
    let x = 0;
    let y = 0;
    let z = 0;
    for (const segment of segments) {
      if (!(segment.weight > 0) || !Number.isFinite(segment.weight)) continue;
      if (segment.positions.length < sampleCount * 3) continue;
      x += (segment.positions[base] ?? 0) * segment.weight;
      y += (segment.positions[base + 1] ?? 0) * segment.weight;
      z += (segment.positions[base + 2] ?? 0) * segment.weight;
    }
    com[base] = x / totalWeight;
    com[base + 1] = y / totalWeight;
    com[base + 2] = z / totalWeight;
  }
  return com;
}

/** COM velocity and acceleration from the position series, central difference plus smoothing. */
export function computeComKinematics(
  positions: Float32Array,
  dt: number,
  smoothingFrames: number,
): { velocity: Float32Array; acceleration: Float32Array } {
  return computeKinematics(positions, dt, smoothingFrames);
}

/** Vertical COM range and mean from the position series. */
export function computeComHeight(positions: Float32Array): {
  minM: number | null;
  maxM: number | null;
  meanM: number | null;
} {
  const count = Math.floor(positions.length / 3);
  if (count === 0) return { minM: null, maxM: null, meanM: null };
  let min = Number.POSITIVE_INFINITY;
  let max = Number.NEGATIVE_INFINITY;
  let total = 0;
  for (let index = 0; index < count; index += 1) {
    const height = positions[index * 3 + 2] ?? 0;
    if (height < min) min = height;
    if (height > max) max = height;
    total += height;
  }
  if (!Number.isFinite(min) || !Number.isFinite(max)) return { minM: null, maxM: null, meanM: null };
  return { minM: min, maxM: max, meanM: total / count };
}
