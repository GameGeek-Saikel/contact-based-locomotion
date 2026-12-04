import type { AnalysisResult } from "../../types/analysis";
import { logicalContacts } from "../analysis/loop";
import {
  estimatePinnedPointVelocity,
  estimateSolePointMotion,
  horizontalVelocitySeries,
  solveSharedGround,
  type GroundPin,
} from "../analysis/slip";
import type { LogicalContact } from "../analysis/loop";

/** Two-pass linear fit of body-ground velocity over one stance. */
export interface ContactVelocityFit {
  /** Fitted relative velocity at the start of the stance, m/s. */
  start: [number, number];
  /** Fitted relative velocity at the end of the stance, m/s. */
  end: [number, number];
  /** Fitted relative acceleration over the stance, m/s². */
  acceleration: [number, number];
  /** Median residual of the samples kept by the second pass, m/s. */
  residualMps: number;
  /** Samples kept by the second pass. */
  samples: number;
  /** Fits performed, always two when the stance has enough samples. */
  iterations: number;
}

/** One logical stance measured against the ground frame under the planted foot. */
export interface ContactMotion {
  contact: LogicalContact;
  /** Sample indices in playback order. A loop-wrapped stance is tail-first, then head. */
  indices: number[];
  /** Time of each sample relative to the start of this logical stance, s. */
  relativeTimes: number[];
  /** Average world-space horizontal velocity of the planted sole during the stance, m/s. */
  footVelocity: [number, number];
  /** World-space horizontal ground velocity used by this stance, m/s. */
  groundVelocity: [number, number];
  /** Total horizontal path the foot travels during the stance, m. */
  footPathM: number;
  /**
   * Robust constant velocity of the pinned contact point, world XY, one entry per stance.
   *
   * This is the velocity the ground must carry so the planted sole stays fixed relative to it.
   * A least-median-of-squares fit rejects probe hand-offs and rolling outliers, so the dominant
   * contact phase wins instead of the average over heel and toe.
   */
  pinVelocity: [number, number];
  /** Median residual of the frame velocities around {@link pinVelocity}, m/s. */
  pinResidualMps: number;
  /** False when the stance has too few frames or the contact point moves incoherently. */
  pinValid: boolean;
  /**
   * True when this stance belongs to the cluster that defines the shared ground.
   *
   * A normal gait repeats the same plant on both legs; their pins agree within measurement noise
   * and both are primary. Only a stance that demands a different ground than the strongest
   * cluster is secondary.
   */
  primary: boolean;
  /**
   * Body COM velocity relative to the ground under the planted foot, world XY, one entry per
   * sample. This is derived from the COM (not the root) and the riveted contact point.
   */
  relativeVelocity: Array<[number, number]>;
  /** Two-pass least-squares fit of the relative velocity over every sample in the stance. */
  fit: ContactVelocityFit;
  /** Rate of change of {@link relativeVelocity}, world XY, one entry per sample. */
  relativeAcceleration: Array<[number, number]>;
  /** Duration-weighted mean of {@link relativeVelocity}, world XY, m/s. */
  meanRelativeVelocity: [number, number];
  /** Measured logical stance duration, s. */
  durationS: number;
}

/** Smallest horizontal speed treated as real motion when choosing a velocity source. */
const MOTION_EPSILON_MPS = 1e-5;
/** Below this speed the virtual ground has no meaningful direction for preview scrolling. */
const PREVIEW_GROUND_MIN_SPEED_MPS = 0.02;
/** A one-shot clip that turns more than this is a pivot, not a treadmill. */
const PREVIEW_PIVOT_YAW_RAD = Math.PI / 6;
/** A fallback ground velocity needs at least this much measured foot travel, m. */
const MIN_FALLBACK_GROUND_TRAVEL_M = 0.02;
/** A contact movement within this angle of the group shares its direction. */
const PREVIEW_DIRECTION_COS = Math.cos((55 * Math.PI) / 180);
/** Minimum pin speed that may define the preview treadmill. */
const PREVIEW_TRACK_MIN_SPEED_MPS = 0.02;

function normalize2(vector: readonly [number, number]): [number, number] | null {
  const length = Math.hypot(vector[0], vector[1]);
  if (!(length > 1e-9) || !Number.isFinite(length)) return null;
  return [vector[0] / length, vector[1] / length];
}

function dot(a: readonly [number, number], b: readonly [number, number]): number {
  return a[0] * b[0] + a[1] * b[1];
}

function sampleCountOf(analysis: AnalysisResult): number {
  return Math.min(
    analysis.series.sampleCount,
    Math.floor(analysis.series.comVelocity.length / 3),
    Math.floor(analysis.series.rootVelocity.length / 3),
  );
}

/** True when a packed velocity series contains any meaningful horizontal motion. */
function hasHorizontalMotion(values: Float32Array, sampleCount: number): boolean {
  for (let index = 0; index < sampleCount; index += 1) {
    const x = values[index * 3] ?? 0;
    const y = values[index * 3 + 1] ?? 0;
    if (Math.hypot(x, y) > MOTION_EPSILON_MPS) return true;
  }
  return false;
}

/**
 * Body-center velocity series used by the contact inversion.
 *
 * The COM is authoritative because profile impulses act on the body center. A few synthetic
 * analyses and legacy fixtures only populate root velocity; use it as a fallback instead of
 * silently treating the body as stationary.
 */
function bodyCenterVelocity(analysis: AnalysisResult, sampleCount: number): Float32Array {
  if (hasHorizontalMotion(analysis.series.comVelocity, sampleCount)) {
    return analysis.series.comVelocity;
  }
  if (hasHorizontalMotion(analysis.series.rootVelocity, sampleCount)) {
    return analysis.series.rootVelocity;
  }
  // Synthetic analyses sometimes populate positions only. Derive the derivative before giving
  // up and treating the body as stationary.
  const dt = analysis.series.sampleRate > 0 ? 1 / analysis.series.sampleRate : 0;
  const fromCom = horizontalVelocitySeries(analysis.series.comPosition, sampleCount, dt);
  if (hasHorizontalMotion(fromCom, sampleCount)) return fromCom;
  return horizontalVelocitySeries(analysis.series.rootPosition, sampleCount, dt);
}

/** Sorted sample indices of a logical stance in playback order. */
function logicalIndices(contact: LogicalContact): number[] {
  const indices: number[] = [];
  for (const fragment of contact.fragments) {
    for (let index = fragment.startIndex; index <= fragment.endIndex; index += 1) {
      indices.push(index);
    }
  }
  return indices;
}

/** Average world-space foot velocity and path length over the logical stance. */
function measureFootTravel(
  analysis: AnalysisResult,
  contact: LogicalContact,
): { velocity: [number, number]; pathM: number } {
  let dx = 0;
  let dy = 0;
  let path = 0;
  for (const fragment of contact.fragments) {
    const positions = analysis.series.feet[fragment.foot].position;
    const start = fragment.startIndex * 3;
    const end = fragment.endIndex * 3;
    const stepX = (positions[end] ?? 0) - (positions[start] ?? 0);
    const stepY = (positions[end + 1] ?? 0) - (positions[start + 1] ?? 0);
    dx += stepX;
    dy += stepY;
    path += Math.hypot(stepX, stepY);
  }
  const duration = contact.durationS;
  if (!(duration > 0) || !Number.isFinite(duration)) return { velocity: [0, 0], pathM: 0 };
  return { velocity: [dx / duration, dy / duration], pathM: path };
}

/** A pin fit for one stance, before the shared ground is chosen. */
interface ContactPin {
  velocity: [number, number];
  residualMps: number;
  frames: number;
  valid: boolean;
}

/**
 * Fit the pinned contact-point velocity for one stance.
 *
 * The planted contact point is a rivet: the ground has to carry it so it does not slide. The
 * shared `estimatePinnedPointVelocity` fit uses frame-to-frame motion of the actual contact
 * probe, not the sole centroid. A rolling foot rotates about that point, so a centroid chord
 * under-reports the treadmill on backward and strafe clips while this point fit stays on the
 * true pivot. The net foot travel is only the fallback when too few frames can be differenced.
 */
function fitContactPin(
  analysis: AnalysisResult,
  contact: LogicalContact,
  indices: readonly number[],
  fallback: [number, number],
): ContactPin {
  const dt = analysis.series.sampleRate > 0 ? 1 / analysis.series.sampleRate : 0;
  const positions = analysis.series.feet[contact.foot].position;
  const fit = estimatePinnedPointVelocity(positions, indices, dt);
  if (fit.velocity !== null) {
    return {
      velocity: [fit.velocity.x, fit.velocity.y],
      residualMps: fit.residualMps ?? 0,
      frames: fit.candidateFrames,
      valid: true,
    };
  }
  const speed = Math.hypot(fallback[0], fallback[1]);
  return {
    velocity: [fallback[0], fallback[1]],
    residualMps: fit.residualMps ?? 0,
    frames: fit.candidateFrames,
    valid: speed > 1e-6,
  };
}

/**
 * Sole-point pin for one logical stance.
 *
 * The analysis carries the skinned sole samples next to the lower probe. The lowest sole point is
 * the material point on the floor; its motion is not disturbed by a heel-toe probe hand-off, so it
 * is the better ground witness whenever the samples exist.
 */
function fitContactSolePin(
  analysis: AnalysisResult,
  contact: LogicalContact,
  indices: readonly number[],
): ContactPin | null {
  const samples = analysis.series.feet[contact.foot];
  if (samples.solePoints === undefined) return null;
  const dt = analysis.series.sampleRate > 0 ? 1 / analysis.series.sampleRate : 0;
  if (!(dt > 0)) return null;
  const motion = estimateSolePointMotion({
    solePoints: samples.solePoints,
    pointCount: samples.solePointCount ?? 1,
    indices,
    dt,
  });
  if (motion.pin.velocity === null) return null;
  return {
    velocity: [motion.pin.velocity.x, motion.pin.velocity.y],
    residualMps: motion.pin.residualMps ?? 0,
    frames: motion.pin.candidateFrames,
    valid: true,
  };
}

/** One stance before the shared ground is known. */
interface ContactFrame {
  contact: LogicalContact;
  indices: number[];
  footVelocity: [number, number];
  footPathM: number;
  pin: ContactPin;
}

/** Combine the contact-patch pins of a logical stance and its loop-seam continuation. */
function contactPatchPin(contact: LogicalContact): ContactPin | null {
  let sumX = 0;
  let sumY = 0;
  let totalWeight = 0;
  let residual = 0;
  for (const fragment of contact.fragments) {
    if (fragment.pinValid !== true || fragment.pinVelocity === undefined) continue;
    const weight = Math.max(1e-6, fragment.durationS);
    sumX += fragment.pinVelocity[0] * weight;
    sumY += fragment.pinVelocity[1] * weight;
    residual += (fragment.pinResidualMps ?? 0) * weight;
    totalWeight += weight;
  }
  if (!(totalWeight > 0)) return null;
  const velocity: [number, number] = [sumX / totalWeight, sumY / totalWeight];
  // A zero pin is a plant that pivots in place, not a missing measurement. Returning null here
  // would fall through to the lowest sole point and invent the rotation as a translation.
  return { velocity, residualMps: residual / totalWeight, frames: contact.fragments.length, valid: true };
}

/** Build the per-stance measurements that do not depend on the shared ground. */
function measureFrames(analysis: AnalysisResult): ContactFrame[] {
  const frames: ContactFrame[] = [];
  for (const contact of logicalContacts(analysis.contacts)) {
    const indices = logicalIndices(contact);
    if (indices.length === 0) continue;
    const travel = measureFootTravel(analysis, contact);
    const solePin = fitContactSolePin(analysis, contact, indices);
    const pointPin = fitContactPin(analysis, contact, indices, travel.velocity);
    // The contact patch (sole centroid) is the authoritative rivet: the lower probe switches
    // between heel and toe inside one stance and its position series jumps, which overstates the
    // floor on strafe and backward plants. The sole point and lower probe are fallbacks.
    const patchPin = contactPatchPin(contact);
    const pin = patchPin ?? solePin ?? (pointPin.valid ? pointPin : pointPin);
    frames.push({
      contact,
      indices,
      footVelocity: travel.velocity,
      footPathM: travel.pathM,
      pin,
    });
  }
  return frames;
}

/** Shared ground plus the stances that define it. */
interface GroundSolution {
  velocity: [number, number] | null;
  /** Parallel to the frames passed in. */
  primary: boolean[];
}

/**
 * Resolve the virtual ground from the per-stance contact pins.
 *
 * Forward gait plants both legs at almost the same speed, so the two pins agree within a few
 * millimetres and both are primary. A backward or strafe stance can roll about a different
 * point; if the pins still agree they share the ground, and only a genuinely different plant is
 * secondary. The winning cluster is never averaged with a disagreeing leg, because that average
 * pins neither foot and is exactly the slide this solve removes. Root-motion clips keep a static
 * floor.
 */
/**
 * Refine the treadmill speed against the probe drift of fully unstable stances.
 *
 * A stable stance has a clean pin; its speed is the ground. When every stance is unstable, the
 * pin fit is reading the probe roll rather than the floor, and the median frame velocity can
 * overstate the body speed by a large share. Searching the speed that keeps the lower probes most
 * nearly planted directly minimizes the visible slide, without changing the ground direction or
 * the per-limb row policy. A mixed clip keeps its stable pin ground: slowing the whole loop to
 * satisfy one dragging leg would make the planted leg slide instead.
 */
function refineUnstableTreadmillSpeed(
  analysis: AnalysisResult,
  frames: readonly ContactFrame[],
  velocity: [number, number],
): [number, number] {
  if (frames.length === 0 || frames.some((frame) => frame.contact.anchor.stable)) return velocity;
  const baseSpeed = Math.hypot(velocity[0], velocity[1]);
  if (!(baseSpeed > 0.05)) return velocity;
  const direction = normalize2(velocity);
  if (direction === null) return velocity;
  const bodyDirection: [number, number] = [-direction[0], -direction[1]];
  const series = analysis.series;
  const positions = frames.map((frame) => series.feet[frame.contact.foot].position);
  const clipDuration = series.times[series.sampleCount - 1] ?? 0;
  const driftAt = (speed: number): number => {
    let maximum = 0;
    frames.forEach((frame, frameIndex) => {
      const array = positions[frameIndex] as Float32Array;
      const firstIndex = frame.indices[0];
      if (firstIndex === undefined) return;
      const firstX = array[firstIndex * 3] ?? 0;
      const firstY = array[firstIndex * 3 + 1] ?? 0;
      const anchorStart = frame.contact.anchor.startTime;
      let firstTime = (series.times[firstIndex] ?? 0) - anchorStart;
      if (firstTime < -1e-6) firstTime += clipDuration;
      for (const index of frame.indices) {
        let time = (series.times[index] ?? 0) - anchorStart;
        if (time < -1e-6) time += clipDuration;
        const dt = time - firstTime;
        const x = (array[index * 3] ?? 0) + speed * bodyDirection[0] * dt;
        const y = (array[index * 3 + 1] ?? 0) + speed * bodyDirection[1] * dt;
        maximum = Math.max(maximum, Math.hypot(x - firstX, y - firstY));
      }
    });
    return maximum;
  };
  let bestSpeed = baseSpeed;
  let bestDrift = driftAt(baseSpeed);
  const minimum = baseSpeed * 0.2;
  const maximum = baseSpeed * 2;
  for (let speed = minimum; speed <= maximum + 1e-9; speed += 0.01) {
    const drift = driftAt(speed);
    if (drift < bestDrift) {
      bestDrift = drift;
      bestSpeed = speed;
    }
  }
  // Only accept a clear improvement inside a narrow band. A search that wants to halve a jog's
  // ground is reading the probe roll, not the floor, and slowing the whole clip would slide the
  // stable contacts. Walk-paced backward plants sit inside this band; a run does not.
  const share = bestSpeed / baseSpeed;
  if (share < 0.62 || share > 1.2 || bestDrift > driftAt(baseSpeed) * 0.9) return velocity;
  return [direction[0] * bestSpeed, direction[1] * bestSpeed];
}

function resolveGroundSolution(
  analysis: AnalysisResult,
  frames: readonly ContactFrame[],
): GroundSolution {
  const allPrimary = new Array<boolean>(frames.length).fill(true);
  if (analysis.rootMotionDetected === "root-motion") {
    return { velocity: [0, 0], primary: allPrimary };
  }
  const analysisHasGround =
    analysis.groundVelocity !== null &&
    analysis.groundVelocity !== undefined &&
    Math.hypot(analysis.groundVelocity[0], analysis.groundVelocity[1]) > 1e-6;
  // When every contact is flagged as sliding and the analyzer has no independent ground, the
  // feet do not describe a treadmill. A zero ground keeps a turn or gesture from scrolling.
  if (frames.length > 0 && !analysisHasGround && frames.every((frame) => !frame.contact.anchor.stable)) {
    return { velocity: [0, 0], primary: allPrimary };
  }
  // The analyzer may already have refined the floor from the contact-mean probe speed. Reuse it;
  // re-solving the pin cluster here would report a different treadmill than the slip metric.
  const refinedGround =
    analysis.groundVelocityRefined === true && analysis.groundVelocity !== null
      ? analysis.groundVelocity
      : null;
  const candidates: Array<{ frame: ContactFrame; pin: GroundPin }> = [];
  for (const frame of frames) {
    if (!frame.pin.valid) continue;
    candidates.push({
      frame,
      pin: {
        velocity: frame.pin.velocity,
        durationS: frame.contact.durationS,
        pathM: frame.footPathM,
        residualMps: frame.pin.residualMps,
        stable: frame.contact.anchor.stable,
      },
    });
  }
  if (candidates.length > 0) {
    const shared = solveSharedGround(candidates.map((entry) => entry.pin));
    if (shared.velocity !== null) {
      const primary = new Array<boolean>(frames.length).fill(false);
      for (let index = 0; index < candidates.length; index += 1) {
        if (shared.primary[index] !== true) continue;
        const frameIndex = frames.indexOf(candidates[index]?.frame as ContactFrame);
        if (frameIndex >= 0) primary[frameIndex] = true;
      }
      if (refinedGround !== null) {
        return { velocity: [refinedGround[0], refinedGround[1]], primary };
      }
      const refined = refineUnstableTreadmillSpeed(
        analysis,
        frames,
        [shared.velocity.x, shared.velocity.y],
      );
      return { velocity: refined, primary };
    }
  }
  if (refinedGround !== null) {
    return { velocity: [refinedGround[0], refinedGround[1]], primary: allPrimary };
  }
  // Below three frame pairs a pin fit cannot separate a probe hand-off from the contact phase.
  // The dominant stance still defines the ground; its net chord is the best remaining estimate.
  const dominant = [...frames].sort((left, right) => right.footPathM - left.footPathM)[0];
  if (dominant !== undefined) {
    const speed = Math.hypot(dominant.footVelocity[0], dominant.footVelocity[1]);
    if (speed > MIN_FALLBACK_GROUND_TRAVEL_M) {
      const primary = new Array<boolean>(frames.length).fill(false);
      const index = frames.indexOf(dominant);
      if (index >= 0) primary[index] = true;
      return { velocity: [dominant.footVelocity[0], dominant.footVelocity[1]], primary };
    }
  }
  if (analysisHasGround && analysis.groundVelocity !== null && analysis.groundVelocity !== undefined) {
    return {
      velocity: [analysis.groundVelocity[0], analysis.groundVelocity[1]],
      primary: allPrimary,
    };
  }
  // A clip with contacts but no trusted ground is not a treadmill. The old pipeline reported a
  // zero ground here, which keeps the pure-animation test and the fallback speed path working.
  return { velocity: frames.length > 0 ? [0, 0] : null, primary: allPrimary };
}

/** Public ground solve used by the preview and by callers that only need the shared vector. */
export function resolveGroundVelocity(analysis: AnalysisResult): [number, number] | null {
  return resolveGroundSolution(analysis, measureFrames(analysis)).velocity;
}

function meanVelocity(samples: readonly [number, number][]): [number, number] {
  if (samples.length === 0) return [0, 0];
  let x = 0;
  let y = 0;
  for (const sample of samples) {
    x += sample[0];
    y += sample[1];
  }
  return [x / samples.length, y / samples.length];
}

/** Central-difference acceleration within each contiguous index run of one stance. */
function relativeAccelerationSeries(
  indices: readonly number[],
  velocity: readonly [number, number][],
  dt: number,
): Array<[number, number]> {
  const acceleration: Array<[number, number]> = indices.map(() => [0, 0]);
  const step = Number.isFinite(dt) && dt > 0 ? dt : 0;
  if (step === 0) return acceleration;
  let start = 0;
  while (start < indices.length) {
    let end = start;
    while (end + 1 < indices.length && (indices[end + 1] ?? 0) === (indices[end] ?? 0) + 1) end += 1;
    for (let offset = start; offset <= end; offset += 1) {
      const before = Math.max(start, offset - 1);
      const after = Math.min(end, offset + 1);
      const span = (after - before) * step;
      if (span <= 0) continue;
      const current = velocity[offset] ?? [0, 0];
      const previous = velocity[before] ?? current;
      const next = velocity[after] ?? current;
      acceleration[offset] = [((next[0] ?? 0) - (previous[0] ?? 0)) / span, ((next[1] ?? 0) - (previous[1] ?? 0)) / span];
    }
    start = end + 1;
  }
  return acceleration;
}

/** Median of a numeric list. */
function medianOf(values: readonly number[]): number {
  if (values.length === 0) return 0;
  const sorted = [...values].sort((a, b) => a - b);
  const middle = Math.floor(sorted.length / 2);
  return sorted.length % 2 === 0 ? ((sorted[middle - 1] ?? 0) + (sorted[middle] ?? 0)) / 2 : (sorted[middle] ?? 0);
}

/**
 * Fit relative velocity over all stance samples, then refit on the inliers.
 *
 * The endpoint solve only reads the first and last samples, so a single noisy landing or toe-off
 * frame can define the whole impulse. A two-pass linear fit uses the middle of the stance as well,
 * rejects the one-frame probe hand-offs, and gives the velocity and acceleration the body
 * actually carried through the contact.
 */
export function fitContactVelocity(
  velocity: readonly [number, number][],
  times: readonly number[],
): ContactVelocityFit {
  const sampleCount = Math.min(velocity.length, times.length);
  if (sampleCount === 0) return { start: [0, 0], end: [0, 0], acceleration: [0, 0], residualMps: 0, samples: 0, iterations: 0 };
  if (sampleCount < 3) {
    const first = velocity[0] ?? [0, 0];
    const last = velocity[sampleCount - 1] ?? first;
    const dt = Math.max(1e-9, (times[sampleCount - 1] ?? 0) - (times[0] ?? 0));
    return {
      start: [first[0], first[1]],
      end: [last[0], last[1]],
      acceleration: [(last[0] - first[0]) / dt, (last[1] - first[1]) / dt],
      residualMps: 0,
      samples: sampleCount,
      iterations: 1,
    };
  }
  let indices = Array.from({ length: sampleCount }, (_, index) => index);
  let fit = { start: [0, 0] as [number, number], end: [0, 0] as [number, number], acceleration: [0, 0] as [number, number], residualMps: 0, samples: sampleCount, iterations: 0 };
  for (let pass = 0; pass < 2; pass += 1) {
    let meanT = 0;
    let meanX = 0;
    let meanY = 0;
    for (const index of indices) {
      meanT += times[index] ?? 0;
      meanX += velocity[index]?.[0] ?? 0;
      meanY += velocity[index]?.[1] ?? 0;
    }
    meanT /= indices.length;
    meanX /= indices.length;
    meanY /= indices.length;
    let covarianceX = 0;
    let covarianceY = 0;
    let varianceT = 0;
    for (const index of indices) {
      const dt = (times[index] ?? 0) - meanT;
      covarianceX += dt * ((velocity[index]?.[0] ?? 0) - meanX);
      covarianceY += dt * ((velocity[index]?.[1] ?? 0) - meanY);
      varianceT += dt * dt;
    }
    if (!(varianceT > 1e-12)) break;
    const slopeX = covarianceX / varianceT;
    const slopeY = covarianceY / varianceT;
    const interceptX = meanX - slopeX * meanT;
    const interceptY = meanY - slopeY * meanT;
    const startTime = times[0] ?? 0;
    const endTime = times[sampleCount - 1] ?? startTime;
    fit = {
      start: [interceptX + slopeX * startTime, interceptY + slopeY * startTime],
      end: [interceptX + slopeX * endTime, interceptY + slopeY * endTime],
      acceleration: [slopeX, slopeY],
      residualMps: 0,
      samples: indices.length,
      iterations: pass + 1,
    };
    const residuals = indices.map((index) => {
      const predictedX = interceptX + slopeX * (times[index] ?? 0);
      const predictedY = interceptY + slopeY * (times[index] ?? 0);
      return Math.hypot((velocity[index]?.[0] ?? 0) - predictedX, (velocity[index]?.[1] ?? 0) - predictedY);
    });
    const median = medianOf(residuals);
    const deviations = residuals.map((value) => Math.abs(value - median));
    const scale = medianOf(deviations);
    const threshold = Math.max(0.12, median + 2.5 * scale);
    const kept = indices.filter((_, offset) => (residuals[offset] ?? 0) <= threshold);
    fit.residualMps = median;
    if (kept.length < 3 || kept.length === indices.length) break;
    indices = kept;
  }
  return fit;
}

/**
 * Measure every logical contact against the shared ground frame.
 *
 * At touchdown the contact point is treated as pinned to the ground. For each sample the body
 * COM velocity minus the shared ground gives the body-center velocity relative to the ground.
 * The primary pin cluster sets that ground; a dragging foot may move over it but never
 * redefines it.
 */
export function measureContactMotions(analysis: AnalysisResult): ContactMotion[] {
  const sampleCount = sampleCountOf(analysis);
  if (sampleCount === 0) return [];
  const bodyVelocity = bodyCenterVelocity(analysis, sampleCount);
  const sampleRate = analysis.series.sampleRate > 0 ? analysis.series.sampleRate : 1;
  const dt = 1 / sampleRate;
  const frames = measureFrames(analysis);
  const solution = resolveGroundSolution(analysis, frames);
  const ground = solution.velocity;
  if (ground === null) return [];

  const motions: ContactMotion[] = [];
  frames.forEach((frame, frameIndex) => {
    const relativeVelocity = frame.indices.map((index): [number, number] => [
      (bodyVelocity[index * 3] ?? 0) - ground[0],
      (bodyVelocity[index * 3 + 1] ?? 0) - ground[1],
    ]);
    const durationS = frame.contact.durationS > 0 ? frame.contact.durationS : frame.indices.length * dt;
    const clipDuration = analysis.series.times[analysis.series.sampleCount - 1] ?? durationS;
    const anchorStart = frame.contact.anchor.startTime;
    const relativeTimes = frame.indices.map((index) => {
      let value = (analysis.series.times[index] ?? 0) - anchorStart;
      if (value < -1e-6) value += clipDuration;
      return value;
    });
    const relativeAcceleration = relativeAccelerationSeries(frame.indices, relativeVelocity, dt);
    const fit = fitContactVelocity(relativeVelocity, relativeTimes);
    motions.push({
      contact: frame.contact,
      indices: frame.indices,
      relativeTimes,
      fit,
      footVelocity: frame.footVelocity,
      groundVelocity: [ground[0], ground[1]],
      footPathM: frame.footPathM,
      pinVelocity: [frame.pin.velocity[0], frame.pin.velocity[1]],
      pinResidualMps: frame.pin.residualMps,
      pinValid: frame.pin.valid,
      primary: solution.primary[frameIndex] === true,
      relativeVelocity,
      relativeAcceleration,
      meanRelativeVelocity: meanVelocity(relativeVelocity),
      durationS,
    });
  });
  return motions;
}

/** Per-sample reference ground velocity of the authored motion, used by the comparison ghost. */
export interface PreviewGroundTrack {
  /** Packed XY ground velocity per sample, 2 floats per sample. */
  velocity: Float32Array;
  /** Packed XY accumulated ground travel per sample, 2 floats per sample. */
  distance: Float32Array;
  sampleCount: number;
  sampleRate: number;
  /** True when the track repeats, so a backwards interval wraps by one cycle. */
  loop: boolean;
}

/** True when the sample index is inside this logical stance. */
function containsIndex(motion: ContactMotion, index: number): boolean {
  for (let offset = 0; offset < motion.indices.length; offset += 1) {
    if (motion.indices[offset] === index) return true;
  }
  return false;
}

/** True when a one-shot clip is a pivot rather than travelling locomotion. */
function isOneShotPivot(analysis: AnalysisResult): boolean {
  if (analysis.loop.mode !== "once") return false;
  let minYaw = Number.POSITIVE_INFINITY;
  let maxYaw = Number.NEGATIVE_INFINITY;
  const count = Math.min(analysis.series.sampleCount, analysis.series.rootYaw.length);
  for (let index = 0; index < count; index += 1) {
    const yaw = analysis.series.rootYaw[index] ?? 0;
    if (yaw < minYaw) minYaw = yaw;
    if (yaw > maxYaw) maxYaw = yaw;
  }
  return count > 1 && maxYaw - minYaw > PREVIEW_PIVOT_YAW_RAD;
}

/**
 * Reference ground track of the authored motion.
 *
 * The CBL replay supplies the character's travel; this track is the measured reference the
 * comparison ghost follows, so a wrong impulse separates from the original animation. A steady
 * loop uses one constant cycle speed: following the planted contact point sample by sample makes
 * the reference accelerate and decelerate with the heel-to-toe roll, which reads as a stutter. A
 * one-shot transition uses the fitted pin of each plant,
 * with the longer contact path leading and an agreeing second foot only refining the value;
 * airborne samples keep and interpolate the last velocity.
 */
export function measurePreviewGroundTrack(analysis: AnalysisResult): PreviewGroundTrack | null {
  if (analysis.rootMotionDetected === "root-motion") return null;
  if (isOneShotPivot(analysis)) return null;
  const sampleCount = analysis.series.sampleCount;
  if (sampleCount < 2) return null;
  // Keep the track and the legacy constant preview in agreement about whether this clip is a
  // treadmill at all; a pure turn must not scroll just because one foot changes phase.
  if (measurePreviewGroundVelocity(analysis) === null) return null;
  const motions = measureContactMotions(analysis);
  if (motions.length === 0) return null;
  const velocity = new Float32Array(sampleCount * 2);
  // A steady loop is a treadmill: one constant ground speed for the whole cycle. Following the
  // fitted pin of each plant sample by sample makes the floor accelerate and decelerate with the
  // heel-to-toe roll, which reads as a stutter even when the character pose is smooth.
  if (analysis.loop.mode === "loop") {
    const ground = resolveGroundVelocity(analysis);
    if (ground === null) return null;
    const frameSeconds = analysis.series.sampleRate > 0 ? 1 / analysis.series.sampleRate : 0;
    const distance = new Float32Array(sampleCount * 2);
    for (let index = 0; index < sampleCount; index += 1) {
      velocity[index * 2] = ground[0];
      velocity[index * 2 + 1] = ground[1];
      if (index > 0) {
        distance[index * 2] = (distance[(index - 1) * 2] ?? 0) + ground[0] * frameSeconds;
        distance[index * 2 + 1] = (distance[(index - 1) * 2 + 1] ?? 0) + ground[1] * frameSeconds;
      }
    }
    return {
      velocity,
      distance,
      sampleCount,
      sampleRate: analysis.series.sampleRate,
      loop: true,
    };
  }
  const known = new Uint8Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    const active = motions.filter((motion) => containsIndex(motion, index));
    if (active.length === 0) continue;
    // A transition that turns on one leg pins that leg. A symmetric two-leg stance has both in
    // the primary cluster and may average them; a dragging second leg never defines the floor.
    const primary = active.filter((motion) => motion.primary);
    const pool = primary.length > 0 ? primary : active;
    const ordered = [...pool].sort((left, right) => right.footPathM - left.footPathM);
    const dominant = ordered[0] as ContactMotion;
    const dominantVelocity = dominant.pinVelocity;
    let sumX = dominantVelocity[0];
    let sumY = dominantVelocity[1];
    let totalWeight = 1;
    const dominantDirection = normalize2(dominantVelocity);
    for (let offset = 1; offset < ordered.length; offset += 1) {
      const frame = ordered[offset] as ContactMotion;
      const velocityAt = frame.pinVelocity;
      const direction = normalize2(velocityAt);
      if (dominantDirection === null || direction === null) continue;
      if (dot(direction, dominantDirection) < PREVIEW_DIRECTION_COS) continue;
      const speed = Math.hypot(velocityAt[0], velocityAt[1]);
      const dominantSpeed = Math.hypot(dominantVelocity[0], dominantVelocity[1]);
      const ratio = speed / Math.max(1e-6, dominantSpeed);
      if (ratio < 0.7 || ratio > 1.4) continue;
      const weight = Math.max(1e-6, frame.footPathM);
      sumX += velocityAt[0] * weight;
      sumY += velocityAt[1] * weight;
      totalWeight += weight;
    }
    velocity[index * 2] = sumX / totalWeight;
    velocity[index * 2 + 1] = sumY / totalWeight;
    known[index] = 1;
  }
  const firstKnown = known.indexOf(1);
  if (firstKnown < 0) return null;
  let lastKnown = -1;
  for (let index = 0; index < sampleCount; index += 1) {
    if (known[index] !== 1) continue;
    if (lastKnown < 0 && index > 0) {
      for (let fill = 0; fill < index; fill += 1) {
        velocity[fill * 2] = velocity[index * 2] ?? 0;
        velocity[fill * 2 + 1] = velocity[index * 2 + 1] ?? 0;
      }
    } else if (lastKnown >= 0 && index > lastKnown + 1) {
      const fromX = velocity[lastKnown * 2] ?? 0;
      const fromY = velocity[lastKnown * 2 + 1] ?? 0;
      const toX = velocity[index * 2] ?? fromX;
      const toY = velocity[index * 2 + 1] ?? fromY;
      const span = index - lastKnown;
      for (let fill = lastKnown + 1; fill < index; fill += 1) {
        const ratio = (fill - lastKnown) / span;
        velocity[fill * 2] = fromX + (toX - fromX) * ratio;
        velocity[fill * 2 + 1] = fromY + (toY - fromY) * ratio;
      }
    }
    lastKnown = index;
  }
  if (lastKnown < sampleCount - 1) {
    // A one-shot transition ends after its last plant; hold the last ground velocity.
    const fromX = velocity[lastKnown * 2] ?? 0;
    const fromY = velocity[lastKnown * 2 + 1] ?? 0;
    for (let fill = lastKnown + 1; fill < sampleCount; fill += 1) {
      velocity[fill * 2] = fromX;
      velocity[fill * 2 + 1] = fromY;
    }
  }
  let maxSpeed = 0;
  for (let index = 0; index < sampleCount; index += 1) {
    maxSpeed = Math.max(maxSpeed, Math.hypot(velocity[index * 2] ?? 0, velocity[index * 2 + 1] ?? 0));
  }
  if (maxSpeed < PREVIEW_TRACK_MIN_SPEED_MPS) return null;
  const distance = new Float32Array(sampleCount * 2);
  const frameSeconds = analysis.series.sampleRate > 0 ? 1 / analysis.series.sampleRate : 0;
  for (let index = 1; index < sampleCount; index += 1) {
    const previousX = velocity[(index - 1) * 2] ?? 0;
    const previousY = velocity[(index - 1) * 2 + 1] ?? 0;
    const currentX = velocity[index * 2] ?? 0;
    const currentY = velocity[index * 2 + 1] ?? 0;
    distance[index * 2] = (distance[(index - 1) * 2] ?? 0) + (previousX + currentX) * 0.5 * frameSeconds;
    distance[index * 2 + 1] = (distance[(index - 1) * 2 + 1] ?? 0) + (previousY + currentY) * 0.5 * frameSeconds;
  }
  return {
    velocity,
    distance,
    sampleCount,
    sampleRate: analysis.series.sampleRate,
    loop: false,
  };
}

/** Reference ground velocity at one playback time from a track, linearly interpolated. */
export function samplePreviewGroundTrack(
  track: PreviewGroundTrack,
  time: number,
): [number, number] | null {
  if (!(track.sampleCount > 1) || !(track.sampleRate > 0)) return null;
  const last = track.sampleCount - 1;
  const position = Math.min(last, Math.max(0, Number.isFinite(time) ? time * track.sampleRate : 0));
  const before = Math.floor(position);
  const after = Math.min(last, before + 1);
  const ratio = position - before;
  const x = (track.velocity[before * 2] ?? 0) + ((track.velocity[after * 2] ?? 0) - (track.velocity[before * 2] ?? 0)) * ratio;
  const y = (track.velocity[before * 2 + 1] ?? 0) + ((track.velocity[after * 2 + 1] ?? 0) - (track.velocity[before * 2 + 1] ?? 0)) * ratio;
  if (!Number.isFinite(x) || !Number.isFinite(y)) return null;
  return [x, y];
}

/**
 * Accumulated reference ground travel between two playback times from a track.
 *
 * A loop wraps the interval by one cycle, so a stamp laid down at the tail touchdown keeps the
 * same world offset when it is shown again at the clip start of the next cycle.
 */
export function measureGroundTravelBetween(
  track: PreviewGroundTrack,
  fromTime: number,
  toTime: number,
): [number, number] | null {
  if (!(track.sampleCount > 1) || !(track.sampleRate > 0)) return null;
  if (!Number.isFinite(fromTime) || !Number.isFinite(toTime)) return null;
  const last = track.sampleCount - 1;
  const distanceAt = (time: number): [number, number] => {
    const position = Math.min(last, Math.max(0, time * track.sampleRate));
    const before = Math.floor(position);
    const after = Math.min(last, before + 1);
    const ratio = position - before;
    return [
      (track.distance[before * 2] ?? 0) + ((track.distance[after * 2] ?? 0) - (track.distance[before * 2] ?? 0)) * ratio,
      (track.distance[before * 2 + 1] ?? 0) + ((track.distance[after * 2 + 1] ?? 0) - (track.distance[before * 2 + 1] ?? 0)) * ratio,
    ];
  };
  const from = distanceAt(fromTime);
  const to = distanceAt(toTime);
  if (toTime >= fromTime || !track.loop) {
    return [to[0] - from[0], to[1] - from[1]];
  }
  const cycle = distanceAt((track.sampleCount - 1) / track.sampleRate);
  return [cycle[0] - from[0] + to[0], cycle[1] - from[1] + to[1]];
}

/**
 * World-space reference ground velocity of the authored motion.
 *
 * The comparison ghost travels opposite to this vector by the negative of the body-center
 * velocity relative to the ground. The primary contact-pin cluster supplies the vector; it is
 * withheld when the measured contacts cancel into a turn or pose rather than sustained travel.
 */
export function measurePreviewGroundVelocity(analysis: AnalysisResult): [number, number] | null {
  // A one-shot pivot rotates the body in place; scrolling the ground under it would contradict
  // the turn. Root-motion turns already bypass the treadmill path in the viewport.
  if (isOneShotPivot(analysis)) return null;
  const motions = measureContactMotions(analysis);
  if (motions.length === 0) return null;
  // A dragging secondary leg does not define the treadmill. Use the primary cluster when one
  // exists so the gate and the root-motion fallback follow the same leg as the pin solve.
  const primary = motions.filter((motion) => motion.primary);
  const source = primary.length > 0 ? primary : motions;
  let totalDuration = 0;
  let bodyPath = 0;
  let x = 0;
  let y = 0;
  for (const motion of source) {
    if (!(motion.durationS > 0)) continue;
    totalDuration += motion.durationS;
    bodyPath += Math.hypot(motion.meanRelativeVelocity[0], motion.meanRelativeVelocity[1]) * motion.durationS;
    x += motion.meanRelativeVelocity[0] * motion.durationS;
    y += motion.meanRelativeVelocity[1] * motion.durationS;
  }
  if (!(totalDuration > 0)) return null;
  x /= totalDuration;
  y /= totalDuration;
  if (!Number.isFinite(x) || !Number.isFinite(y)) return null;
  const netBodySpeed = Math.hypot(x, y);
  const averageBodyPathSpeed = bodyPath / totalDuration;
  if (netBodySpeed < averageBodyPathSpeed * 0.6) return null;
  if (netBodySpeed < PREVIEW_GROUND_MIN_SPEED_MPS) return null;
  // The treadmill ground runs opposite to the body. An in-place clip uses the fitted pin itself;
  // a root-motion clip uses the counter-translation the preview needs if the body were held still.
  if (analysis.rootMotionDetected === "in-place") {
    const ground = resolveGroundVelocity(analysis);
    if (ground !== null) return [ground[0], ground[1]];
  }
  return [-x, -y];
}
