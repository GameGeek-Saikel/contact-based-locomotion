/**
 * Rotation-aware foot kinematics.
 *
 * A rigid foot on the ground moves as a translation plus a yaw about the vertical axis. A single
 * heel or toe probe reports both at once: the probe arcs with the yaw, so its velocity is not the
 * body translation. This module separates the two at every sample. A flat patch is pinned by its
 * centroid translation, so a foot that twists in place reports no translation. A rolling foot is
 * pinned by its lowest point, which is the only point on the floor; the heel and toe pair is
 * treated the same way.
 */

/** One frame of rotation-aware foot motion. */
export interface FootFrameMotion {
  /** Translation witness of the patch, world XY, m/s: the centroid or the rolling contact. */
  pivot: [number, number];
  /** Horizontal velocity of the patch centroid, world XY, m/s. */
  translation: [number, number];
  /** Yaw rate about the world +Z axis, rad/s; counter-clockwise positive. */
  yawRate: number;
  /** Largest horizontal distance of a sole point from the centroid, m. */
  radiusM: number;
  /** Height of the lowest sole point, m. */
  lowestHeightM: number;
}

/** Packed per-sample foot kinematics. */
export interface FootMotionSeries {
  /** Packed world XY pivot velocity, 2 floats per sample. */
  pivotVelocity: Float32Array;
  /** Yaw rate per sample, rad/s. */
  yawRate: Float32Array;
  sampleCount: number;
}

/** Points within this height band of the lowest point are considered grounded, m. */
const GROUND_BAND_M = 0.012;

/** Below this yaw rate the patch has no usable rotation estimate, rad/s. */
const MIN_YAW_RATE = 1e-4;

/**
 * Motion of a packed point set at one sample.
 *
 * The per-point velocities are central differences over the sample grid. The translation and yaw
 * are the least-squares rigid velocity field over the points. A patch whose points span more than
 * {@link GROUND_BAND_M} in height is rolling: its lowest point is the contact and supplies the
 * pivot. A flatter patch is in contact everywhere and supplies its centroid translation.
 *
 * @returns The frame motion, or null when the sample has no usable neighbors.
 */
export function measurePackedPointMotion(
  positions: Float32Array,
  pointCount: number,
  index: number,
  sampleCount: number,
  dt: number,
): FootFrameMotion | null {
  const count = Math.max(1, Math.floor(pointCount));
  if (sampleCount < 2 || !(dt > 0) || index < 0 || index >= sampleCount) return null;
  const before = Math.max(0, index - 1);
  const after = Math.min(sampleCount - 1, index + 1);
  const span = (after - before) * dt;
  if (!(span > 0)) return null;
  const current = index * count * 3;
  let cx = 0;
  let cy = 0;
  let lowest = Number.POSITIVE_INFINITY;
  let valid = 0;
  for (let point = 0; point < count; point += 1) {
    const base = current + point * 3;
    const x = positions[base];
    const y = positions[base + 1];
    const z = positions[base + 2];
    if (x === undefined || y === undefined || !Number.isFinite(x) || !Number.isFinite(y)) continue;
    cx += x;
    cy += y;
    if (z !== undefined && Number.isFinite(z)) lowest = Math.min(lowest, z);
    valid += 1;
  }
  if (valid === 0) return null;
  cx /= valid;
  cy /= valid;
  let highest = Number.NEGATIVE_INFINITY;
  let tX = 0;
  let tY = 0;
  let cross = 0;
  let variance = 0;
  let radius = 0;
  let lowestZ = Number.POSITIVE_INFINITY;
  let lowestFound = false;
  let lowestVx = 0;
  let lowestVy = 0;
  for (let point = 0; point < count; point += 1) {
    const base = current + point * 3;
    const beforeBase = before * count * 3 + point * 3;
    const afterBase = after * count * 3 + point * 3;
    const x = positions[base];
    const y = positions[base + 1];
    const z = positions[base + 2];
    const x0 = positions[beforeBase];
    const y0 = positions[beforeBase + 1];
    const x1 = positions[afterBase];
    const y1 = positions[afterBase + 1];
    if (x === undefined || y === undefined || x0 === undefined || y0 === undefined || x1 === undefined || y1 === undefined) continue;
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(x0) || !Number.isFinite(y0) || !Number.isFinite(x1) || !Number.isFinite(y1)) continue;
    const vx = (x1 - x0) / span;
    const vy = (y1 - y0) / span;
    const rx = x - cx;
    const ry = y - cy;
    tX += vx;
    tY += vy;
    // v = t + w * (-ry, rx), so w = (rx * vy - ry * vx) / |r|^2.
    cross += rx * vy - ry * vx;
    variance += rx * rx + ry * ry;
    radius = Math.max(radius, Math.hypot(rx, ry));
    if (z !== undefined && Number.isFinite(z)) {
      highest = Math.max(highest, z);
      if (z < lowestZ) {
        lowestZ = z;
        lowestVx = vx;
        lowestVy = vy;
        lowestFound = true;
      }
    }
  }
  if (!Number.isFinite(variance) || variance <= 1e-12) {
    // A single point (or coincident points) cannot separate translation from rotation.
    const fallbackX = tX / Math.max(1, count);
    const fallbackY = tY / Math.max(1, count);
    return {
      pivot: [fallbackX, fallbackY],
      translation: [fallbackX, fallbackY],
      yawRate: 0,
      radiusM: 0,
      lowestHeightM: Number.isFinite(lowest) ? lowest : 0,
    };
  }
  const translation: [number, number] = [tX / valid, tY / valid];
  const yawRate = Math.abs(cross / variance) > 1e-9 ? cross / variance : 0;
  // A flat patch is in contact with all of its points, so the rotation about the patch centre
  // cancels in the centroid translation and a foot that only twists reports no translation. A
  // rolling foot is not flat: only its lowest point is on the floor, and that point moves with the
  // ground while the rest of the patch arcs around it. Choosing the lowest point there keeps the
  // ball pin instead of the instantaneous centre that sits inside the foot.
  const flat = Number.isFinite(highest) && Number.isFinite(lowest) && highest - lowest <= GROUND_BAND_M;
  const pivot: [number, number] = !flat && lowestFound
    ? [lowestVx, lowestVy]
    : translation;
  return {
    pivot,
    translation,
    yawRate: Math.abs(yawRate) > MIN_YAW_RATE ? yawRate : 0,
    radiusM: radius,
    lowestHeightM: Number.isFinite(lowest) ? lowest : 0,
  };
}

/** Motion of the heel and toe probe pair at one sample. */
export function measureProbePairMotion(
  heel: Float32Array,
  toe: Float32Array,
  index: number,
  sampleCount: number,
  dt: number,
): FootFrameMotion | null {
  if (sampleCount < 2 || !(dt > 0) || index < 0 || index >= sampleCount) return null;
  const before = Math.max(0, index - 1);
  const after = Math.min(sampleCount - 1, index + 1);
  const span = (after - before) * dt;
  if (!(span > 0)) return null;
  const heelX = heel[index * 3];
  const heelY = heel[index * 3 + 1];
  const heelZ = heel[index * 3 + 2];
  const toeX = toe[index * 3];
  const toeY = toe[index * 3 + 1];
  const toeZ = toe[index * 3 + 2];
  if (heelX === undefined || heelY === undefined || toeX === undefined || toeY === undefined) return null;
  if (![heelX, heelY, toeX, toeY].every(Number.isFinite)) return null;
  const heelVx = ((heel[after * 3] ?? heelX) - (heel[before * 3] ?? heelX)) / span;
  const heelVy = ((heel[after * 3 + 1] ?? heelY) - (heel[before * 3 + 1] ?? heelY)) / span;
  const toeVx = ((toe[after * 3] ?? toeX) - (toe[before * 3] ?? toeX)) / span;
  const toeVy = ((toe[after * 3 + 1] ?? toeY) - (toe[before * 3 + 1] ?? toeY)) / span;
  const dx = toeX - heelX;
  const dy = toeY - heelY;
  const lengthSquared = dx * dx + dy * dy;
  const yawRate = lengthSquared > 1e-9 ? ((toeVx - heelVx) * dy - (toeVy - heelVy) * dx) / lengthSquared : 0;
  const translation: [number, number] = [(heelVx + toeVx) * 0.5, (heelVy + toeVy) * 0.5];
  const heelHeight = heelZ ?? 0;
  const toeHeight = toeZ ?? 0;
  const lowest = Math.min(heelHeight, toeHeight);
  const flat = Math.abs(heelHeight - toeHeight) <= GROUND_BAND_M;
  // A flat pair is pinned by its midpoint; a rolling pair is pinned by the lower probe, which is
  // the one still on the floor.
  let pivot: [number, number] = translation;
  if (!flat) pivot = heelHeight <= toeHeight ? [heelVx, heelVy] : [toeVx, toeVy];
  return {
    pivot,
    translation,
    yawRate: Math.abs(yawRate) > MIN_YAW_RATE ? yawRate : 0,
    radiusM: Math.sqrt(lengthSquared) * 0.5,
    lowestHeightM: lowest,
  };
}

/** Build the per-sample pivot and yaw series of one foot from its sole points. */
export function measureSoleMotionSeries(
  positions: Float32Array,
  pointCount: number,
  sampleCount: number,
  dt: number,
): FootMotionSeries | null {
  if (sampleCount < 2 || !(dt > 0)) return null;
  const pivotVelocity = new Float32Array(sampleCount * 2);
  const yawRate = new Float32Array(sampleCount);
  let measured = 0;
  for (let index = 0; index < sampleCount; index += 1) {
    const motion = measurePackedPointMotion(positions, pointCount, index, sampleCount, dt);
    if (motion === null) continue;
    pivotVelocity[index * 2] = motion.pivot[0];
    pivotVelocity[index * 2 + 1] = motion.pivot[1];
    yawRate[index] = motion.yawRate;
    measured += 1;
  }
  return measured === 0 ? null : { pivotVelocity, yawRate, sampleCount };
}

/** Build the per-sample pivot and yaw series of one foot from its probes. */
export function measureProbeMotionSeries(
  heel: Float32Array,
  toe: Float32Array,
  sampleCount: number,
  dt: number,
): FootMotionSeries | null {
  if (sampleCount < 2 || !(dt > 0)) return null;
  const pivotVelocity = new Float32Array(sampleCount * 2);
  const yawRate = new Float32Array(sampleCount);
  let measured = 0;
  for (let index = 0; index < sampleCount; index += 1) {
    const motion = measureProbePairMotion(heel, toe, index, sampleCount, dt);
    if (motion === null) continue;
    pivotVelocity[index * 2] = motion.pivot[0];
    pivotVelocity[index * 2 + 1] = motion.pivot[1];
    yawRate[index] = motion.yawRate;
    measured += 1;
  }
  return measured === 0 ? null : { pivotVelocity, yawRate, sampleCount };
}

/** Robust constant velocity of a packed pivot series over discrete sample indices. */
export interface PivotFit {
  velocity: [number, number] | null;
  residualMps: number;
  frames: number;
  /** Largest distance the fitted point drifts over the range, m. */
  driftM: number;
}

/**
 * Fit one constant velocity to the pivot series over a contact range.
 *
 * The pivot series already removes the foot yaw, so the fit only has to reject probe hand-offs and
 * landing or lift-off frames. The median of the inliers is the ground velocity that keeps the
 * planted point still; a zero velocity is a valid answer for a pure pivot and must not be treated
 * as a failed fit.
 */
export function fitPivotSeries(
  series: FootMotionSeries,
  indices: readonly number[],
  dt: number,
): PivotFit {
  if (indices.length < 2 || !(dt > 0)) return { velocity: null, residualMps: 0, frames: 0, driftM: 0 };
  const velocities: Array<[number, number]> = [];
  for (const index of indices) {
    const vx = series.pivotVelocity[index * 2];
    const vy = series.pivotVelocity[index * 2 + 1];
    if (vx === undefined || vy === undefined || !Number.isFinite(vx) || !Number.isFinite(vy)) continue;
    velocities.push([vx, vy]);
  }
  if (velocities.length < 2) return { velocity: null, residualMps: 0, frames: velocities.length, driftM: 0 };
  // Least-median-of-squares: the candidate whose median residual is smallest is the dominant phase.
  let bestX = velocities[0]?.[0] ?? 0;
  let bestY = velocities[0]?.[1] ?? 0;
  let bestMedian = Number.POSITIVE_INFINITY;
  for (const candidate of velocities) {
    const residuals = velocities.map((velocity) => Math.hypot(velocity[0] - candidate[0], velocity[1] - candidate[1]));
    residuals.sort((left, right) => left - right);
    const middle = Math.floor(residuals.length / 2);
    const value = residuals.length % 2 === 0
      ? ((residuals[middle - 1] ?? 0) + (residuals[middle] ?? 0)) * 0.5
      : residuals[middle] ?? 0;
    if (value < bestMedian) {
      bestMedian = value;
      bestX = candidate[0];
      bestY = candidate[1];
    }
  }
  const band = Math.max(0.05, bestMedian * 2.5);
  let inliers = velocities.filter((velocity) => Math.hypot(velocity[0] - bestX, velocity[1] - bestY) <= band);
  if (inliers.length < 2) inliers = velocities;
  const xs = inliers.map((velocity) => velocity[0]).sort((left, right) => left - right);
  const ys = inliers.map((velocity) => velocity[1]).sort((left, right) => left - right);
  const middle = Math.floor(inliers.length / 2);
  const x = inliers.length % 2 === 0 ? ((xs[middle - 1] ?? 0) + (xs[middle] ?? 0)) * 0.5 : xs[middle] ?? 0;
  const y = inliers.length % 2 === 0 ? ((ys[middle - 1] ?? 0) + (ys[middle] ?? 0)) * 0.5 : ys[middle] ?? 0;
  const residuals = inliers.map((velocity) => Math.hypot(velocity[0] - x, velocity[1] - y)).sort((left, right) => left - right);
  const residualMps = residuals.length % 2 === 0
    ? ((residuals[middle - 1] ?? 0) + (residuals[middle] ?? 0)) * 0.5
    : residuals[middle] ?? 0;
  // Drift is the largest inlier deviation from the fitted line; a pivot has a small drift even
  // when its instantaneous velocity is nonzero.
  const duration = Math.max(0, (indices[indices.length - 1] ?? 0) - (indices[0] ?? 0)) * dt;
  return {
    velocity: [x, y],
    residualMps,
    frames: inliers.length,
    driftM: Math.max(0, residualMps) * Math.max(0, duration),
  };
}

/** Median yaw rate of one contact range, rad/s. */
export function medianYawRate(
  series: FootMotionSeries,
  indices: readonly number[],
): number {
  const values: number[] = [];
  for (const index of indices) {
    const value = series.yawRate[index];
    if (value !== undefined && Number.isFinite(value)) values.push(value);
  }
  if (values.length === 0) return 0;
  values.sort((left, right) => left - right);
  const middle = Math.floor(values.length / 2);
  return values.length % 2 === 0 ? ((values[middle - 1] ?? 0) + (values[middle] ?? 0)) * 0.5 : values[middle] ?? 0;
}

/** Net yaw over one contact range, rad. */
export function integrateYawRate(
  series: FootMotionSeries,
  indices: readonly number[],
  dt: number,
): number {
  if (!(dt > 0)) return 0;
  let total = 0;
  for (const index of indices) {
    const value = series.yawRate[index];
    if (value !== undefined && Number.isFinite(value)) total += value * dt;
  }
  return total;
}
