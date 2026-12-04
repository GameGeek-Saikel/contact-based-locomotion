/**
 * Virtual ground analysis for in-place clips.
 *
 * In a root-motion clip a planted sole is static in world space, so world velocity is already
 * the contact-frame velocity. In an in-place clip the root stays at the origin while the planted
 * sole travels backward at the virtual body speed. Measuring contact speed or slip in world space
 * would therefore mark every stance frame as a fast slide. The ground velocity is estimated from
 * the support phase, and contact speed and slip are measured relative to it.
 */

import type { Foot } from "../../types/common";
import { FEET } from "../../types/common";
import type { ContactRange } from "./contact";
import { mean, median, percentile } from "./stats";
import { t } from "../../i18n";

/** World-space velocity of the ground under a planted foot, m/s. */
export interface GroundVelocity {
  x: number;
  y: number;
}

/** Inputs of the virtual ground velocity estimate. */
export interface GroundVelocityInput {
  /** Contact-point world positions, 3 floats per sample. */
  positions: Record<Foot, Float32Array>;
  /** Sole height above the world ground plane, m. */
  heights: Record<Foot, Float32Array>;
  /** Horizontal world velocity, packed 3 floats per sample. */
  velocities: Record<Foot, Float32Array>;
  sampleCount: number;
  sampleRateHz: number;
  /** Absolute height ceiling for support candidates, m. Guards against a low support fraction. */
  supportHeightLimitM: number;
}

/** Result of the virtual ground velocity estimate. */
export interface GroundVelocityEstimate {
  /** Ground velocity, or null when the support phase cannot constrain it. */
  velocity: GroundVelocity | null;
  /** Number of frames used as support candidates. */
  candidateFrames: number;
  /** Median residual of the candidate velocities against the estimate, m/s. */
  residualMps: number | null;
  /** Human readable reason why the estimate is unavailable. */
  reason: string | null;
}

/** Share of the lowest support-candidate frames that estimate the ground velocity. */
const SUPPORT_FRAME_FRACTION = 0.4;
/** Candidate velocities whose median residual exceeds this are not a stable support phase. */
const MAX_RESIDUAL_MPS = 0.35;
/** Minimum candidate duration that can constrain the ground velocity, s. */
const MIN_CANDIDATE_SECONDS = 0.1;

function emptyEstimate(reason: string): GroundVelocityEstimate {
  return { velocity: null, candidateFrames: 0, residualMps: null, reason };
}

/**
 * Estimate the world velocity of the virtual ground from the frames where one sole is lowest.
 * The lower foot of each frame is the support candidate; the lowest 40% of those frames are
 * used, and the component-wise median is the ground velocity. The estimate is rejected when
 * there are too few candidates or when the candidate speeds disagree.
 */
export function estimateGroundVelocity(input: GroundVelocityInput): GroundVelocityEstimate {
  const count = Math.max(
    0,
    Math.min(
      input.sampleCount,
      Math.floor(input.positions.left.length / 3),
      Math.floor(input.positions.right.length / 3),
      Math.floor(input.heights.left.length),
      Math.floor(input.heights.right.length),
      Math.floor(input.velocities.left.length / 3),
      Math.floor(input.velocities.right.length / 3),
    ),
  );
  if (count === 0) return emptyEstimate(t("analysis-slip-no-samples"));

  const candidateHeights: number[] = [];
  const candidateX: number[] = [];
  const candidateY: number[] = [];
  for (let index = 0; index < count; index += 1) {
    const leftHeight = input.heights.left[index];
    const rightHeight = input.heights.right[index];
    if (
      leftHeight === undefined ||
      rightHeight === undefined ||
      !Number.isFinite(leftHeight) ||
      !Number.isFinite(rightHeight)
    ) {
      continue;
    }
    const useLeft = leftHeight <= rightHeight;
    const height = useLeft ? leftHeight : rightHeight;
    const velocity = useLeft ? input.velocities.left : input.velocities.right;
    const base = index * 3;
    const vx = velocity[base] ?? 0;
    const vy = velocity[base + 1] ?? 0;
    if (!Number.isFinite(vx) || !Number.isFinite(vy)) continue;
    candidateHeights.push(height);
    candidateX.push(vx);
    candidateY.push(vy);
  }
  if (candidateHeights.length === 0) return emptyEstimate(t("analysis-slip-no-support-candidates"));

  const percentileLimit = percentile(candidateHeights, SUPPORT_FRAME_FRACTION * 100);
  if (percentileLimit === null) return emptyEstimate(t("analysis-slip-no-support-candidates"));
  // The absolute ceiling keeps the lowest 40% from reaching into swing frames when the support
  // phase covers less than 40% of the clip (or the clip is mostly airborne).
  const heightLimit = Math.min(percentileLimit, input.supportHeightLimitM);
  const supportX: number[] = [];
  const supportY: number[] = [];
  for (let index = 0; index < candidateHeights.length; index += 1) {
    if ((candidateHeights[index] ?? Number.POSITIVE_INFINITY) > heightLimit) continue;
    supportX.push(candidateX[index] ?? 0);
    supportY.push(candidateY[index] ?? 0);
  }

  const minCandidates = Math.max(3, Math.ceil(input.sampleRateHz * MIN_CANDIDATE_SECONDS));
  if (supportX.length < minCandidates) {
    return emptyEstimate(t("analysis-slip-support-few", { count: supportX.length, minimum: minCandidates }));
  }
  const x = median(supportX);
  const y = median(supportY);
  if (x === null || y === null) return emptyEstimate(t("analysis-slip-support-speed-invalid"));
  const residuals = supportX.map((value, index) =>
    Math.hypot(value - x, (supportY[index] ?? y) - y),
  );
  const residualMps = median(residuals);
  if (residualMps === null) return emptyEstimate(t("analysis-slip-support-speed-invalid"));
  if (residualMps > MAX_RESIDUAL_MPS) {
    return {
      velocity: null,
      candidateFrames: supportX.length,
      residualMps,
      reason: t("analysis-slip-support-unstable", { residual: residualMps.toFixed(3) }),
    };
  }
  return { velocity: { x, y }, candidateFrames: supportX.length, residualMps, reason: null };
}

/** Inputs of the sole-point ground refinement. */
export interface SoleGroundVelocityInput {
  /** Packed sole point world velocities per foot, sampleCount * pointCount * 3. */
  pointVelocities: Record<Foot, Float32Array>;
  /** Sole points stored per foot per sample. */
  pointCount: Record<Foot, number>;
  /** 1 while the foot is in contact. */
  contactFlags: Record<Foot, Uint8Array>;
  sampleCount: number;
}

/** Robust-trim iterations of the sole-point median refinement. */
const REFINE_ITERATIONS = 3;
/** Minimum contact point samples that can constrain a sole-point estimate. */
const REFINE_MIN_SAMPLES = 8;
/** Absolute floor of the residual gate, m/s. */
const REFINE_RESIDUAL_FLOOR_MPS = 0.6;
/** Residual gate as a share of the estimated ground speed. */
const REFINE_RESIDUAL_SHARE = 0.15;
/** Share of the ground speed used as the robust-trim band. */
const REFINE_TRIM_SHARE = 0.25;
/** Absolute floor of the robust-trim band, m/s. */
const REFINE_TRIM_FLOOR_MPS = 0.25;

/**
 * Refine the virtual ground velocity from every sole point.
 *
 * The lower-probe estimate can pick one end of the foot while the other end is the real rivet,
 * and a strafe can make it disagree with itself. Every point that is inside a confirmed contact
 * moves with the ground except the rolling or dragging minority, so a trimmed component-wise
 * median over all contact-point velocities recovers the shared ground. A residual above the
 * speed-relative gate means the feet do not share one ground and the estimate is rejected.
 */
export function refineGroundVelocityWithSolePoints(
  input: SoleGroundVelocityInput,
): GroundVelocityEstimate {
  const count = Math.max(0, input.sampleCount);
  if (count === 0) return emptyEstimate(t("analysis-slip-no-samples"));
  const allX: number[] = [];
  const allY: number[] = [];
  for (const foot of FEET) {
    const velocity = input.pointVelocities[foot];
    const flags = input.contactFlags[foot];
    const points = Math.max(1, input.pointCount[foot]);
    const frames = Math.min(count, Math.floor(velocity.length / 3 / points), flags.length);
    for (let index = 0; index < frames; index += 1) {
      if (flags[index] !== 1) continue;
      for (let point = 0; point < points; point += 1) {
        const base = (index * points + point) * 3;
        const x = velocity[base] ?? 0;
        const y = velocity[base + 1] ?? 0;
        if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
        allX.push(x);
        allY.push(y);
      }
    }
  }
  if (allX.length < REFINE_MIN_SAMPLES) {
    return emptyEstimate(t("analysis-slip-refine-few", { count: allX.length, minimum: REFINE_MIN_SAMPLES }));
  }
  let ground: GroundVelocity = { x: 0, y: 0 };
  let keptX = allX;
  let keptY = allY;
  for (let iteration = 0; iteration < REFINE_ITERATIONS; iteration += 1) {
    const x = median(keptX);
    const y = median(keptY);
    if (x === null || y === null) return emptyEstimate(t("analysis-slip-contact-speed-invalid"));
    ground = { x, y };
    const band = Math.max(REFINE_TRIM_FLOOR_MPS, Math.hypot(x, y) * REFINE_TRIM_SHARE);
    const nextX: number[] = [];
    const nextY: number[] = [];
    for (let index = 0; index < allX.length; index += 1) {
      const dx = (allX[index] ?? 0) - x;
      const dy = (allY[index] ?? 0) - y;
      if (Math.hypot(dx, dy) <= band) {
        nextX.push(allX[index] ?? 0);
        nextY.push(allY[index] ?? 0);
      }
    }
    if (nextX.length < REFINE_MIN_SAMPLES) break;
    const moved = Math.hypot((median(nextX) ?? x) - x, (median(nextY) ?? y) - y);
    keptX = nextX;
    keptY = nextY;
    if (moved < 1e-4) break;
  }
  const residuals = keptX.map((value, index) =>
    Math.hypot(value - ground.x, (keptY[index] ?? ground.y) - ground.y),
  );
  const residualMps = median(residuals);
  if (residualMps === null) return emptyEstimate(t("analysis-slip-contact-speed-invalid"));
  const speed = Math.hypot(ground.x, ground.y);
  const limit = Math.max(REFINE_RESIDUAL_FLOOR_MPS, speed * REFINE_RESIDUAL_SHARE);
  if (residualMps > limit) {
    return {
      velocity: null,
      candidateFrames: keptX.length,
      residualMps,
      reason: t("analysis-slip-contact-inconsistent", { residual: residualMps.toFixed(3) }),
    };
  }
  return { velocity: ground, candidateFrames: keptX.length, residualMps, reason: null };
}

/** Minimum contact frames before the centroid fit is trusted. */
const PATCH_MIN_FRAMES = 3;
/** Absolute floor of the accepted centroid velocity residual, m/s. */
const PATCH_RESIDUAL_FLOOR_MPS = 0.12;
/** Largest accepted centroid velocity residual as a share of the contact speed. */
const PATCH_MAX_RELATIVE_RESIDUAL = 0.5;

/** Inputs of the contact-patch velocity estimate. */
export interface ContactPatchVelocityInput {
  /** Packed sole world positions per foot, sampleCount * pointCount * 3. */
  solePoints: Float32Array;
  /** Sole points stored per foot per sample. */
  pointCount: number;
  /** Inclusive sample range of one contact. */
  range: ContactRange;
  /** Sample interval, s. */
  dt: number;
}

/** Estimate result for one contact patch. */
export interface ContactPatchVelocityEstimate {
  velocity: GroundVelocity | null;
  candidateFrames: number;
  residualMps: number | null;
  reason: string | null;
}

/**
 * Estimate the ground velocity from the sole centroid of one contact.
 *
 * A calibrated heel or toe probe is a point on a bone, so it rotates around the ankle during a
 * heel-to-toe roll and moves faster or slower than the floor. The sole centroid is a material
 * point of the foot: rigid rotation cancels in its average, so its net displacement over a
 * planted stance is the ground displacement. Fitting a line to the centroid removes the small
 * arc a rolling foot still adds and gives the velocity the floor must carry to keep the foot
 * pinned for the whole stance.
 */
export function estimateContactPatchVelocity(
  input: ContactPatchVelocityInput,
): ContactPatchVelocityEstimate {
  const points = Math.max(1, input.pointCount);
  const start = Math.max(0, input.range.startIndex);
  const end = Math.max(start, input.range.endIndex);
  const dt = Number.isFinite(input.dt) && input.dt > 0 ? input.dt : 0;
  const times: number[] = [];
  const xs: number[] = [];
  const ys: number[] = [];
  for (let index = start; index <= end; index += 1) {
    const base = index * points * 3;
    let sumX = 0;
    let sumY = 0;
    let count = 0;
    for (let point = 0; point < points; point += 1) {
      const x = input.solePoints[base + point * 3];
      const y = input.solePoints[base + point * 3 + 1];
      if (x === undefined || y === undefined || !Number.isFinite(x) || !Number.isFinite(y)) continue;
      sumX += x;
      sumY += y;
      count += 1;
    }
    if (count === 0) continue;
    times.push((index - start) * dt);
    xs.push(sumX / count);
    ys.push(sumY / count);
  }
  if (xs.length < PATCH_MIN_FRAMES || !(dt > 0)) {
    return { velocity: null, candidateFrames: xs.length, residualMps: null, reason: t("analysis-slip-contact-frames-short") };
  }
  const meanT = mean(times);
  const meanX = mean(xs);
  const meanY = mean(ys);
  let covarianceX = 0;
  let covarianceY = 0;
  let varianceT = 0;
  for (let index = 0; index < times.length; index += 1) {
    const delta = (times[index] ?? 0) - (meanT ?? 0);
    covarianceX += delta * ((xs[index] ?? 0) - (meanX ?? 0));
    covarianceY += delta * ((ys[index] ?? 0) - (meanY ?? 0));
    varianceT += delta * delta;
  }
  if (!(varianceT > 1e-12)) {
    return { velocity: null, candidateFrames: xs.length, residualMps: null, reason: t("analysis-slip-duration-short") };
  }
  const slopeX = covarianceX / varianceT;
  const slopeY = covarianceY / varianceT;
  const speed = Math.hypot(slopeX, slopeY);
  if (!(speed > 1e-6)) {
    return { velocity: null, candidateFrames: xs.length, residualMps: 0, reason: t("analysis-slip-no-horizontal-motion") };
  }
  const frameResiduals: number[] = [];
  for (let index = 1; index < times.length; index += 1) {
    const frameX = ((xs[index] ?? 0) - (xs[index - 1] ?? 0)) / dt;
    const frameY = ((ys[index] ?? 0) - (ys[index - 1] ?? 0)) / dt;
    frameResiduals.push(Math.hypot(frameX - slopeX, frameY - slopeY));
  }
  const residualMps = median(frameResiduals) ?? 0;
  const limit = Math.max(PATCH_RESIDUAL_FLOOR_MPS, speed * PATCH_MAX_RELATIVE_RESIDUAL);
  if (residualMps > limit) {
    return {
      velocity: null,
      candidateFrames: xs.length,
      residualMps,
      reason: t("analysis-slip-patch-inconsistent", { residual: residualMps.toFixed(3) }),
    };
  }
  return { velocity: { x: slopeX, y: slopeY }, candidateFrames: xs.length, residualMps, reason: null };
}

/** Slip measured for one contact range. */
export interface RangeSlip {
  /** Accumulated horizontal slip distance relative to the ground, m. */
  distanceM: number;
  /** Largest frame-to-frame slip speed, m/s. */
  maxSpeedMps: number;
  /** Accumulated slip at each sample of the range; length = end - start + 1. */
  perSample: Float32Array;
}

/**
 * Measure slip for one contact range from the sole sample points.
 * A foot is slipping only when none of its sole points stays planted: during a heel-to-toe roll
 * the toe point is still fixed while the patch centroid moves. Each frame therefore contributes
 * the smallest residual travel over the points, and a range with a planted point has no slip.
 * `ground` is the world velocity of the ground a planted sole follows: a constant vector for a
 * loop, or one vector per sample for a one-shot whose body speed changes every stance. Null means
 * a static ground (root-motion clips).
 */
export function measureRangeSlip(
  solePoints: Float32Array,
  pointCount: number,
  range: ContactRange,
  dt: number,
  ground: GroundVelocity | Float32Array | null,
): RangeSlip {
  const length = Math.max(0, range.endIndex - range.startIndex + 1);
  const perSample = new Float32Array(length);
  const step = Number.isFinite(dt) && dt > 0 ? dt : 0;
  const points = Math.max(1, pointCount);
  const movingGround = ground instanceof Float32Array ? ground : null;
  const constantGround = movingGround === null && ground !== null ? (ground as GroundVelocity) : null;
  const groundX = constantGround === null ? 0 : constantGround.x;
  const groundY = constantGround === null ? 0 : constantGround.y;
  let distance = 0;
  let maxSpeed = 0;
  for (let offset = 1; offset < length; offset += 1) {
    const index = range.startIndex + offset;
    const previous = index - 1;
    const stepX = movingGround === null ? groundX : movingGround[index * 2] ?? 0;
    const stepY = movingGround === null ? groundY : movingGround[index * 2 + 1] ?? 0;
    let smallest = Number.POSITIVE_INFINITY;
    for (let point = 0; point < points; point += 1) {
      const base = (index * points + point) * 3;
      const previousBase = (previous * points + point) * 3;
      const deltaX = (solePoints[base] ?? 0) - (solePoints[previousBase] ?? 0) - stepX * step;
      const deltaY = (solePoints[base + 1] ?? 0) - (solePoints[previousBase + 1] ?? 0) - stepY * step;
      const travel = Math.hypot(deltaX, deltaY);
      if (travel < smallest) smallest = travel;
    }
    if (!Number.isFinite(smallest)) smallest = 0;
    distance += smallest;
    const speed = step === 0 ? 0 : smallest / step;
    if (speed > maxSpeed) maxSpeed = speed;
    perSample[offset] = distance;
  }
  return { distanceM: distance, maxSpeedMps: maxSpeed, perSample };
}

/** Horizontal world velocity per sample from a packed 3-float position series. */
export function horizontalVelocitySeries(
  positions: Float32Array,
  sampleCount: number,
  dt: number,
): Float32Array {
  const velocity = new Float32Array(sampleCount * 3);
  const step = Number.isFinite(dt) && dt > 0 ? dt : 0;
  for (let index = 0; index < sampleCount; index += 1) {
    const before = Math.max(0, index - 1);
    const after = Math.min(sampleCount - 1, index + 1);
    const span = (after - before) * step;
    if (span <= 0) continue;
    const beforeBase = before * 3;
    const afterBase = after * 3;
    const base = index * 3;
    velocity[base] = ((positions[afterBase] ?? 0) - (positions[beforeBase] ?? 0)) / span;
    velocity[base + 1] = ((positions[afterBase + 1] ?? 0) - (positions[beforeBase + 1] ?? 0)) / span;
  }
  return velocity;
}


/** Minimum frame pairs before a robust pinned-point fit is trusted. */
const PIN_MIN_FRAMES = 3;
/** Absolute floor of the accepted pin residual, m/s. */
const PIN_RESIDUAL_FLOOR_MPS = 0.08;
/** Largest accepted pin residual as a share of the pin speed. */
const PIN_MAX_RELATIVE_RESIDUAL = 0.45;

/** Robust constant velocity of one contact point over a contact interval. */
export interface PinnedPointEstimate {
  /** Fitted pin velocity, or null when the point moves incoherently. */
  velocity: GroundVelocity | null;
  /** Median residual of the frame velocities around {@link velocity}, m/s. */
  residualMps: number | null;
  /** Number of consecutive frame pairs used by the fit. */
  candidateFrames: number;
  /** Human readable reason why the estimate is unavailable. */
  reason: string | null;
}

/** Fit one robust constant velocity to per-sample point velocities. */
function fitPinnedVelocities(velocities: readonly [number, number][]): PinnedPointEstimate {
  const empty = (reason: string): PinnedPointEstimate => ({
    velocity: null,
    residualMps: null,
    candidateFrames: 0,
    reason,
  });
  if (velocities.length < PIN_MIN_FRAMES) {
    return { ...empty(t("analysis-slip-pin-few-pairs")), candidateFrames: velocities.length };
  }
  let bestX = velocities[0]?.[0] ?? 0;
  let bestY = velocities[0]?.[1] ?? 0;
  let bestMedian = Number.POSITIVE_INFINITY;
  for (const candidate of velocities) {
    const residuals = velocities.map((velocity) =>
      Math.hypot(velocity[0] - candidate[0], velocity[1] - candidate[1]),
    );
    const score = median(residuals);
    if (score !== null && score < bestMedian) {
      bestMedian = score;
      bestX = candidate[0];
      bestY = candidate[1];
    }
  }
  if (!Number.isFinite(bestMedian)) return empty(t("analysis-slip-pin-invalid"));
  const band = Math.max(PIN_RESIDUAL_FLOOR_MPS * 0.6, bestMedian * 2);
  let inliers = velocities.filter((velocity) =>
    Math.hypot(velocity[0] - bestX, velocity[1] - bestY) <= band,
  );
  if (inliers.length < PIN_MIN_FRAMES) inliers = [...velocities];
  const x = median(inliers.map((velocity) => velocity[0])) ?? bestX;
  const y = median(inliers.map((velocity) => velocity[1])) ?? bestY;
  const residualMps =
    median(inliers.map((velocity) => Math.hypot(velocity[0] - x, velocity[1] - y))) ?? bestMedian;
  const speed = Math.hypot(x, y);
  if (!(speed > 1e-6)) {
    return { velocity: null, residualMps, candidateFrames: inliers.length, reason: t("analysis-slip-no-horizontal-motion") };
  }
  const limit = Math.max(PIN_RESIDUAL_FLOOR_MPS, speed * PIN_MAX_RELATIVE_RESIDUAL);
  if (residualMps > limit) {
    return {
      velocity: null,
      residualMps,
      candidateFrames: inliers.length,
      reason: t("analysis-slip-pin-inconsistent", { residual: residualMps.toFixed(3) }),
    };
  }
  return { velocity: { x, y }, residualMps, candidateFrames: inliers.length, reason: null };
}

/**
 * Fit one contact point as a rivet over its contact frames.
 *
 * The point moves with the ground while it is planted, so frame-to-frame displacements sample
 * the ground velocity. A least-median-of-squares pass ignores the short heel-to-toe or probe
 * hand-offs that would drag a centroid chord away from the real pin; the median of the inliers
 * is the constant velocity the ground must carry. This is deliberately point based: a rolling
 * foot rotates about its contact point, so neither the sole centroid nor a whole-stance chord is
 * the pin.
 */
export function estimatePinnedPointVelocity(
  positions: Float32Array,
  indices: readonly number[],
  dt: number,
): PinnedPointEstimate {
  if (!(dt > 0) || indices.length < 2) {
    return { velocity: null, residualMps: null, candidateFrames: 0, reason: t("analysis-slip-contact-frames-short") };
  }
  const velocities: Array<[number, number]> = [];
  for (let offset = 1; offset < indices.length; offset += 1) {
    const current = indices[offset];
    const previous = indices[offset - 1];
    if (current === undefined || previous === undefined) continue;
    // A wrapped stance has a time gap between its two fragments; never difference across it.
    if (current !== previous + 1) continue;
    const base = current * 3;
    const previousBase = previous * 3;
    const dx = (positions[base] ?? 0) - (positions[previousBase] ?? 0);
    const dy = (positions[base + 1] ?? 0) - (positions[previousBase + 1] ?? 0);
    const vx = dx / dt;
    const vy = dy / dt;
    if (!Number.isFinite(vx) || !Number.isFinite(vy)) continue;
    if (Math.hypot(vx, vy) > 30) continue;
    velocities.push([vx, vy]);
  }
  return fitPinnedVelocities(velocities);
}

/** Per-sample motion of the grounded sole point over one contact. */
export interface SolePointMotion {
  /** Velocity of the lowest sole point at each requested index; null when unavailable. */
  velocities: Array<[number, number] | null>;
  /** Robust constant velocity of the same point over the contact. */
  pin: PinnedPointEstimate;
}

/** Index of the lowest sole point at one sample; ties keep the first point. */
function lowestSolePoint(solePoints: Float32Array, pointCount: number, index: number): number {
  const base = index * pointCount * 3;
  let lowest = 0;
  let lowestZ = Number.POSITIVE_INFINITY;
  for (let point = 0; point < pointCount; point += 1) {
    const z = solePoints[base + point * 3 + 2] ?? Number.POSITIVE_INFINITY;
    if (Number.isFinite(z) && z < lowestZ) {
      lowestZ = z;
      lowest = point;
    }
  }
  return lowest;
}

/**
 * Measure the grounded sole point's motion over one contact.
 *
 * The heel and toe probes are points on the foot bone: during a heel-to-toe roll the lower probe
 * switches and its position series jumps, which makes a single-probe pin overstate the floor on
 * strafe and backward plants. The lowest skinned sole point is the material point touching the
 * floor, so differencing that same point inside each contiguous fragment gives the ground motion
 * without a probe hand-off. The pin is the robust constant of that series.
 */
export function estimateSolePointMotion(input: {
  solePoints: Float32Array;
  pointCount: number;
  indices: readonly number[];
  dt: number;
}): SolePointMotion {
  const pointCount = Math.max(1, Math.floor(input.pointCount));
  const velocities: Array<[number, number] | null> = input.indices.map(() => null);
  const empty: PinnedPointEstimate = { velocity: null, residualMps: null, candidateFrames: 0, reason: t("analysis-slip-contact-frames-short") };
  if (!(input.dt > 0) || input.indices.length < 2) return { velocities, pin: empty };
  const usable: Array<[number, number]> = [];
  let start = 0;
  while (start < input.indices.length) {
    let end = start;
    while (
      end + 1 < input.indices.length &&
      (input.indices[end + 1] ?? 0) === (input.indices[end] ?? 0) + 1
    ) {
      end += 1;
    }
    for (let offset = start; offset <= end; offset += 1) {
      const index = input.indices[offset];
      if (index === undefined) continue;
      const before = input.indices[Math.max(start, offset - 1)];
      const after = input.indices[Math.min(end, offset + 1)];
      if (before === undefined || after === undefined) continue;
      const span = (after - before) * input.dt;
      if (!(span > 0)) continue;
      const point = lowestSolePoint(input.solePoints, pointCount, index);
      const beforeBase = (before * pointCount + point) * 3;
      const afterBase = (after * pointCount + point) * 3;
      const vx = ((input.solePoints[afterBase] ?? 0) - (input.solePoints[beforeBase] ?? 0)) / span;
      const vy = ((input.solePoints[afterBase + 1] ?? 0) - (input.solePoints[beforeBase + 1] ?? 0)) / span;
      if (!Number.isFinite(vx) || !Number.isFinite(vy) || Math.hypot(vx, vy) > 30) continue;
      velocities[offset] = [vx, vy];
      usable.push([vx, vy]);
    }
    start = end + 1;
  }
  return { velocities, pin: fitPinnedVelocities(usable) };
}

/** Inputs of the contact-mean ground refinement. */
export interface ContactMeanRefinementInput {
  /** World-space probe position per foot, 3 floats per sample. */
  positions: Record<Foot, Float32Array>;
  /** Contact ranges with their probe indices. */
  contacts: readonly {
    foot: Foot;
    startIndex: number;
    endIndex: number;
  }[];
  /** Shared ground before refinement, m/s. */
  ground: GroundVelocity;
  /** Sample times, s. */
  times: Float32Array;
}

/** Smallest ground speed that can define a treadmill for the refinement. */
const REFINE_MIN_GROUND_SPEED_MPS = 0.05;
/** Fastest ground the contact mean may rewrite; a jog keeps its pin speed. */
const REFINE_MAX_GROUND_SPEED_MPS = 2;
/** Lowest and highest speed share the contact mean may return. */
const REFINE_MIN_SHARE = 0.62;
const REFINE_MAX_SHARE = 1.2;

/**
 * Recover the cycle ground from the mean probe speed of every contact.
 *
 * A least-median pin follows the fastest part of the heel-to-toe roll and overstates the floor
 * on backward plants. A duration-weighted mean of the frame-to-frame probe speeds is the average
 * body speed that keeps the probe where it landed; the per-frame shape is left to the generator.
 * The analyzer uses this contact mean instead of a constant-speed drift minimum, so the generator
 * can follow the within-stance shape without inheriting a slow floor. A speed outside the
 * acceptance band is rejected, so a fast jog cannot be halved.
 */
export function refineGroundVelocityFromContactMean(
  input: ContactMeanRefinementInput,
): GroundVelocity | null {
  if (input.contacts.length === 0) return null;
  const speed = Math.hypot(input.ground.x, input.ground.y);
  if (!(speed > REFINE_MIN_GROUND_SPEED_MPS) || speed > REFINE_MAX_GROUND_SPEED_MPS) return null;
  const directionX = input.ground.x / speed;
  const directionY = input.ground.y / speed;
  let sumSpeed = 0;
  let totalDuration = 0;
  for (const contact of input.contacts) {
    const positions = input.positions[contact.foot];
    const startIndex = Math.max(0, contact.startIndex);
    const endIndex = Math.max(startIndex + 1, contact.endIndex);
    const dt = input.times[startIndex + 1] !== undefined && input.times[startIndex] !== undefined
      ? (input.times[startIndex + 1] ?? 0) - (input.times[startIndex] ?? 0)
      : 0;
    if (!(dt > 0)) continue;
    const speeds: number[] = [];
    for (let index = startIndex; index <= endIndex; index += 1) {
      const before = Math.max(startIndex, index - 1);
      const after = Math.min(endIndex, index + 1);
      const span = (after - before) * dt;
      if (!(span > 0)) continue;
      const vx = ((positions[after * 3] ?? 0) - (positions[before * 3] ?? 0)) / span;
      const vy = ((positions[after * 3 + 1] ?? 0) - (positions[before * 3 + 1] ?? 0)) / span;
      speeds.push(vx * directionX + vy * directionY);
    }
    if (speeds.length === 0) continue;
    // Five-sample median removes the toe-off and probe-switch spikes before the mean.
    const cleaned = speeds.map((_, index) => {
      const window = speeds.slice(Math.max(0, index - 2), Math.min(speeds.length, index + 3)).sort((a, b) => a - b);
      return window[Math.floor(window.length / 2)] ?? 0;
    });
    const mean = cleaned.reduce((sum, value) => sum + value, 0) / cleaned.length;
    const duration = (input.times[endIndex] ?? 0) - (input.times[startIndex] ?? 0);
    if (!(duration > 1e-6)) continue;
    sumSpeed += mean * duration;
    totalDuration += duration;
  }
  if (!(totalDuration > 1e-6)) return null;
  const mean: GroundVelocity = { x: directionX * (sumSpeed / totalDuration), y: directionY * (sumSpeed / totalDuration) };
  const meanSpeed = Math.hypot(mean.x, mean.y);
  if (!(meanSpeed > REFINE_MIN_GROUND_SPEED_MPS)) return null;
  const share = meanSpeed / speed;
  if (share < REFINE_MIN_SHARE || share > REFINE_MAX_SHARE) return null;
  const dot = (mean.x * input.ground.x + mean.y * input.ground.y) / (meanSpeed * speed);
  if (dot < 0.9) return null;
  return mean;
}

/** One contact pin offered to the shared-ground solve. */
export interface GroundPin {
  velocity: [number, number];
  durationS: number;
  /** Horizontal path the contact point travelled during the stance, m. */
  pathM: number;
  /** Median residual of the pin fit, m/s. A clean pin is a better ground witness. */
  residualMps: number;
  /** True when the contact was measured as a stable plant. */
  stable: boolean;
}

/** Shared ground and the contacts that define it. */
export interface SharedGroundSolution {
  /** Weighted mean of the primary cluster, or null when no pin is usable. */
  velocity: GroundVelocity | null;
  /** True for each pin in the primary cluster. */
  primary: boolean[];
  /** Number of distinct pin clusters. */
  clusterCount: number;
}

/**
 * Default displacement two pins may disagree by and still share one ground, m.
 *
 * A normal gait repeats the same plant on both legs; a few millimetres to two centimetres of
 * source asymmetry is not a primary/secondary distinction. Twenty millimetres keeps that noise
 * together while a real drag or a role split (more than five percent of the stance speed) still
 * separates.
 */
export const GROUND_PIN_AGREEMENT_M = 0.02;

/**
 * Resolve one ground from per-contact pins.
 *
 * Pins that agree within {@link GROUND_PIN_AGREEMENT_M} over their contact duration form one
 * cluster; the cluster that carries the cleanest, longest pin is primary. Only when no cluster
 * covers every contact is there a primary/secondary distinction. The returned vector is the
 * weighted mean of the primary cluster, never a mean across disagreeing legs.
 */
export function solveSharedGround(
  pins: readonly GroundPin[],
  toleranceM: number = GROUND_PIN_AGREEMENT_M,
): SharedGroundSolution {
  const count = pins.length;
  const primary = new Array<boolean>(count).fill(false);
  if (count === 0) return { velocity: null, primary, clusterCount: 0 };
  const parent = Array.from({ length: count }, (_, index) => index);
  const find = (index: number): number => {
    let root = index;
    while (parent[root] !== root) root = parent[root] ?? root;
    while (parent[index] !== root) {
      const next = parent[index] ?? root;
      parent[index] = root;
      index = next;
    }
    return root;
  };
  const union = (left: number, right: number): void => {
    const a = find(left);
    const b = find(right);
    if (a !== b) parent[b] = a;
  };
  const usable: number[] = [];
  for (let index = 0; index < count; index += 1) {
    const velocity = pins[index]?.velocity;
    if (velocity === undefined) continue;
    if (!Number.isFinite(velocity[0]) || !Number.isFinite(velocity[1])) continue;
    usable.push(index);
  }
  if (usable.length === 0) return { velocity: null, primary, clusterCount: 0 };
  for (let i = 0; i < usable.length; i += 1) {
    for (let j = i + 1; j < usable.length; j += 1) {
      const leftIndex = usable[i] as number;
      const rightIndex = usable[j] as number;
      const left = pins[leftIndex] as GroundPin;
      const right = pins[rightIndex] as GroundPin;
      const duration = Math.max(1e-3, Math.min(left.durationS, right.durationS));
      const separation = Math.hypot(
        left.velocity[0] - right.velocity[0],
        left.velocity[1] - right.velocity[1],
      );
      if (separation * duration <= Math.max(1e-6, toleranceM)) union(leftIndex, rightIndex);
    }
  }
  const clusters = new Map<number, number[]>();
  for (const index of usable) {
    const root = find(index);
    const members = clusters.get(root);
    if (members === undefined) clusters.set(root, [index]);
    else members.push(index);
  }
  let best: number[] = [];
  let bestScore = Number.NEGATIVE_INFINITY;
  for (const members of clusters.values()) {
    let score = 0;
    for (const index of members) {
      const pin = pins[index] as GroundPin;
      const speed = Math.hypot(pin.velocity[0], pin.velocity[1]);
      // A clean, long pin is the best witness for the floor. Path alone would prefer a fast
      // push-off probe, and speed alone would prefer a dragging foot; both have a high residual.
      const cleanliness = 1 / (Math.max(0, pin.residualMps) + PIN_RESIDUAL_FLOOR_MPS * 0.25);
      const reach = Math.max(pin.pathM, speed * Math.max(0, pin.durationS) * 0.25);
      score += reach * cleanliness * (pin.stable ? 1.05 : 1);
    }
    if (score > bestScore) {
      bestScore = score;
      best = members;
    }
  }
  let sumX = 0;
  let sumY = 0;
  let weight = 0;
  for (const index of best) {
    const pin = pins[index] as GroundPin;
    const w = Math.max(1e-6, pin.durationS) * (pin.stable ? 1.2 : 0.8);
    sumX += pin.velocity[0] * w;
    sumY += pin.velocity[1] * w;
    weight += w;
    primary[index] = true;
  }
  if (!(weight > 0)) return { velocity: null, primary, clusterCount: clusters.size };
  return {
    velocity: { x: sumX / weight, y: sumY / weight },
    primary,
    clusterCount: clusters.size,
  };
}

/** Feet iterated in a stable order. */
export { FEET };
