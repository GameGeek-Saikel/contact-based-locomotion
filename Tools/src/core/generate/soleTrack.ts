import type { AnalysisResult } from "../../types/analysis";
import { FEET } from "../../types/common";
import type { Foot } from "../../types/common";
import { logicalContacts } from "../analysis/loop";

/**
 * Body motion that keeps the loaded sole still, measured frame by frame.
 *
 * The track answers one question: as the animation advances, how far must the body move so the
 * ground point under each loaded foot stays where it is? Every frame contributes the displacement
 * that cancels the least-moving material sole point, the gait's own contact point. A least-squares
 * pass then joins those per-frame demands into one smooth trajectory: a double support is a shared
 * fit, a flight holds the speed the body left with, and a loop closes its seam.
 *
 * The residual the track leaves is the visible slip: the per-frame distance from the sole point
 * that the body could not pin. The generator authors the drive rows against this motion, and the
 * viewport draws the same residual.
 */

/** Height above the lowest sole point that still counts as contact material, m. */
const CONTACT_POINT_BAND_M = 0.03;
/** Weight of the no-impulse hold through flight and the stance boundaries. */
const FLIGHT_HOLD_WEIGHT = 20;
/** Weight of the weak second-difference regularizer. */
const SMOOTHNESS_WEIGHT = 2e-3;
/** Weight of the seam-speed anchor. A loop uses it to define the closing speed. */
const ENTRY_ANCHOR_WEIGHT_LOOP = 1e2;
const ENTRY_ANCHOR_WEIGHT_ONCE = 1;
/** Time a plant needs to settle before its ground point carries the body, s. */
const SETTLE_RAMP_S = 0.06;
/** Smallest share a landing or lifting plant keeps, so a foot is never fully ignored. */
const SETTLE_FLOOR = 0.15;
/** Weight of the measured entry-speed prior when the seam closure alone cannot fix the speed. */
const SEAM_PRIOR_WEIGHT = 0.05;
/** Passes of contact-point selection against the current trajectory. */
const SELECTION_PASSES = 3;
/** Ridge added to the normal matrix so a silent span cannot make it singular. */
const RIDGE = 1e-12;

/** One foot's material sole points, packed `count * 3` floats per sample. */
interface GroundPoints {
  count: number;
  values: Float32Array;
}

/** Body motion of the clip that keeps every loaded contact point planted. */
export interface SoleTrack {
  sampleCount: number;
  sampleRate: number;
  /** Body displacement from the clip start, world XY, m. */
  x: Float64Array;
  y: Float64Array;
  /** Body velocity at each sample, world XY, m/s. The last sample repeats its predecessor. */
  vx: Float64Array;
  vy: Float64Array;
  /** Body acceleration at each sample, world XY, m/s². */
  ax: Float64Array;
  ay: Float64Array;
  /** Displacement one cycle accumulates for a loop, world XY, m. */
  cycleDisplacement: [number, number];
  /** Accumulated sole residual of each logical stance, m, in logical-stance order. */
  soleSlipM: number[];
  /** Largest single-frame sole residual, m. */
  peakResidualM: number;
}

/** One logical stance's sole residual under a body-displacement function. */
export interface SoleSlipSample {
  foot: Foot;
  contactIndex: number;
  /** Sample index this stance's residual starts at, in playback order. */
  firstIndex: number;
  /** Accumulated residual distance over the stance, m. */
  slipM: number;
  /** Largest single-frame residual, m. */
  peakM: number;
}

/** Body displacement at a clip time, world XY, m. */
export type TrackDisplacement = (timeS: number) => [number, number] | null;

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

/** Material sole points of one foot; the lower probes stand in when no sole cloud exists. */
function groundPointsOf(analysis: AnalysisResult, foot: Foot): GroundPoints {
  const series = analysis.series.feet[foot];
  if (series.solePoints !== undefined && series.solePoints.length >= 3) {
    return { count: Math.max(1, series.solePointCount ?? 1), values: series.solePoints };
  }
  const heel = series.heelProbe;
  const toe = series.toeProbe;
  if (heel !== undefined && toe !== undefined) {
    const sampleCount = analysis.series.sampleCount;
    const values = new Float32Array(sampleCount * 6);
    for (let index = 0; index < sampleCount; index += 1) {
      values[index * 6] = heel[index * 3] ?? 0;
      values[index * 6 + 1] = heel[index * 3 + 1] ?? 0;
      values[index * 6 + 2] = heel[index * 3 + 2] ?? 0;
      values[index * 6 + 3] = toe[index * 3] ?? 0;
      values[index * 6 + 4] = toe[index * 3 + 1] ?? 0;
      values[index * 6 + 5] = toe[index * 3 + 2] ?? 0;
    }
    return { count: 2, values };
  }
  return { count: 1, values: series.position };
}

/** One material point of one sample. */
function pointOf(points: GroundPoints, index: number, point: number): [number, number, number] {
  const base = (index * points.count + point) * 3;
  return [points.values[base] ?? 0, points.values[base + 1] ?? 0, points.values[base + 2] ?? 0];
}

/** True when the foot carries a confirmed contact at the sample. */
function isLoaded(analysis: AnalysisResult, foot: Foot, index: number): boolean {
  return analysis.series.feet[foot].contact[index] === 1;
}

/**
 * Candidate body displacements between two frames of one foot, world XY, m.
 *
 * The candidate is the negated travel of a material point: moving the body by it leaves that
 * point on the ground. Only points that stay inside the contact band at both frames compete; a
 * point that has already lifted or rolled off cannot be the floor witness.
 */
function candidateDemands(
  analysis: AnalysisResult,
  foot: Foot,
  points: GroundPoints,
  index: number,
): Array<[number, number]> | null {
  if (!isLoaded(analysis, foot, index) || !isLoaded(analysis, foot, index + 1)) return null;
  let lowest = Number.POSITIVE_INFINITY;
  for (let point = 0; point < points.count; point += 1) {
    const before = pointOf(points, index, point)[2];
    const after = pointOf(points, index + 1, point)[2];
    lowest = Math.min(lowest, Math.min(before, after));
  }
  const demands: Array<[number, number]> = [];
  for (let point = 0; point < points.count; point += 1) {
    const before = pointOf(points, index, point);
    const after = pointOf(points, index + 1, point);
    if (Math.max(before[2], after[2]) > lowest + CONTACT_POINT_BAND_M) continue;
    demands.push([-(after[0] - before[0]), -(after[1] - before[1])]);
  }
  return demands.length > 0 ? demands : null;
}

/** Candidate closest to the current body estimate; the minimum-residual rule of the slip layer. */
function pickDemand(candidates: readonly [number, number][], guessX: number, guessY: number): [number, number] {
  let best = candidates[0] as [number, number];
  let bestDistance = Number.POSITIVE_INFINITY;
  for (const candidate of candidates) {
    const distance = Math.hypot(candidate[0] - guessX, candidate[1] - guessY);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = candidate;
    }
  }
  return best;
}

/**
 * Symmetric positive-definite normal matrix with half-bandwidth two.
 *
 * One frame is one unknown, so every equation of a track refers to at most three neighbouring
 * frames and the normal matrix keeps one main diagonal and two super-diagonals. The seam closure is
 * not an equation here: it is imposed by solving twice with the seam speed set to zero and one,
 * then taking the linear combination that closes the cycle.
 */
class BandMatrix {
  readonly size: number;
  readonly main: Float64Array;
  readonly sup1: Float64Array;
  readonly sup2: Float64Array;
  private readonly factorDiagonal: Float64Array;
  private readonly factor1: Float64Array;
  private readonly factor2: Float64Array;

  constructor(size: number) {
    this.size = size;
    this.main = new Float64Array(size);
    this.sup1 = new Float64Array(size);
    this.sup2 = new Float64Array(size);
    this.factorDiagonal = new Float64Array(size);
    this.factor1 = new Float64Array(size);
    this.factor2 = new Float64Array(size);
  }

  /**
   * Add one equation's normal form.
   *
   * The coefficients of an equation do not depend on the axis: the x and y channels share this
   * matrix and only their right-hand sides differ. A term with a negative index is the fixed
   * origin and contributes nothing.
   */
  add(terms: ReadonlyArray<readonly [number, number]>, weight: number): void {
    for (let i = 0; i < terms.length; i += 1) {
      const [row, rowCoefficient] = terms[i] as readonly [number, number];
      if (row < 0) continue;
      for (let j = 0; j < terms.length; j += 1) {
        const [column, columnCoefficient] = terms[j] as readonly [number, number];
        if (column < 0) continue;
        // Only the upper triangle is stored, so each symmetric pair is added once: the lower
        // triangle is never visited.
        if (row > column) continue;
        const value = weight * rowCoefficient * columnCoefficient;
        const span = column - row;
        if (span === 0) this.main[row] = (this.main[row] ?? 0) + value;
        else if (span === 1) this.sup1[row] = (this.sup1[row] ?? 0) + value;
        else if (span === 2) this.sup2[row] = (this.sup2[row] ?? 0) + value;
      }
    }
  }

  /** Add the weighted right-hand side of one equation to one axis vector. */
  addRhs(rhs: Float64Array, terms: ReadonlyArray<readonly [number, number]>, value: number, weight: number): void {
    for (const [index, coefficient] of terms) {
      if (index < 0) continue;
      rhs[index] = (rhs[index] ?? 0) + weight * coefficient * value;
    }
  }

  /** LDLᵀ factorization in place; false when the matrix is not positive definite. */
  factor(): boolean {
    const size = this.size;
    const diagonal = this.factorDiagonal;
    const l1 = this.factor1;
    const l2 = this.factor2;
    for (let i = 0; i < size; i += 1) {
      let pivot = this.main[i] ?? 0;
      if (i >= 1) pivot -= (l1[i - 1] ?? 0) ** 2 * (diagonal[i - 1] ?? 0);
      if (i >= 2) pivot -= (l2[i - 2] ?? 0) ** 2 * (diagonal[i - 2] ?? 0);
      if (!(Math.abs(pivot) > 1e-14)) return false;
      diagonal[i] = pivot;
      if (i + 1 < size) {
        let value = this.sup1[i] ?? 0;
        if (i >= 1) value -= (l2[i - 1] ?? 0) * (l1[i - 1] ?? 0) * (diagonal[i - 1] ?? 0);
        l1[i] = value / pivot;
      }
      if (i + 2 < size) {
        l2[i] = (this.sup2[i] ?? 0) / pivot;
      }
    }
    return true;
  }

  /** Solve one right-hand side after {@link factor}. */
  solve(rhs: Float64Array): Float64Array | null {
    const size = this.size;
    const solution = new Float64Array(size);
    const intermediate = new Float64Array(size);
    for (let i = 0; i < size; i += 1) {
      let value = rhs[i] ?? 0;
      if (i >= 1) value -= (this.factor1[i - 1] ?? 0) * (intermediate[i - 1] ?? 0);
      if (i >= 2) value -= (this.factor2[i - 2] ?? 0) * (intermediate[i - 2] ?? 0);
      intermediate[i] = value;
    }
    for (let i = 0; i < size; i += 1) {
      intermediate[i] = (intermediate[i] ?? 0) / (this.factorDiagonal[i] ?? 1);
    }
    for (let i = size - 1; i >= 0; i -= 1) {
      let value = intermediate[i] ?? 0;
      if (i + 1 < size) value -= (this.factor1[i] ?? 0) * (solution[i + 1] ?? 0);
      if (i + 2 < size) value -= (this.factor2[i] ?? 0) * (solution[i + 2] ?? 0);
      solution[i] = value;
    }
    for (let i = 0; i < size; i += 1) {
      if (!Number.isFinite(solution[i] ?? Number.NaN)) return null;
    }
    return solution;
  }
}

/** Accumulated sole residual of every logical stance under a body-displacement function. */
export function measureSoleSlip(
  analysis: AnalysisResult,
  at: TrackDisplacement,
): SoleSlipSample[] {
  const series = analysis.series;
  const reports: SoleSlipSample[] = [];
  const counters = new Map<Foot, number>();
  const pointsByFoot: Record<Foot, GroundPoints> = {
    left: groundPointsOf(analysis, "left"),
    right: groundPointsOf(analysis, "right"),
  };
  for (const stance of logicalContacts(analysis.contacts)) {
    const points = pointsByFoot[stance.foot];
    let slipM = 0;
    let peakM = 0;
    let firstIndex = -1;
    for (const fragment of stance.fragments) {
      // The touchdown frame has no previous pose inside the stance, so its residual would compare
      // a grounded point with a swing pose. The slip path starts one frame after touchdown.
      for (let index = Math.max(1, fragment.startIndex + 1); index <= fragment.endIndex; index += 1) {
        const previous = at(series.times[index - 1] ?? 0);
        const current = at(series.times[index] ?? 0);
        if (previous === null || current === null) continue;
        const bodyX = current[0] - previous[0];
        const bodyY = current[1] - previous[1];
        let residual = Number.POSITIVE_INFINITY;
        for (let point = 0; point < points.count; point += 1) {
          const before = pointOf(points, index - 1, point);
          const after = pointOf(points, index, point);
          const travel = Math.hypot(after[0] - before[0] + bodyX, after[1] - before[1] + bodyY);
          if (travel < residual) residual = travel;
        }
        if (!Number.isFinite(residual)) continue;
        if (firstIndex < 0) firstIndex = index - 1;
        slipM += residual;
        peakM = Math.max(peakM, residual);
      }
    }
    const contactIndex = counters.get(stance.foot) ?? 0;
    counters.set(stance.foot, contactIndex + 1);
    reports.push({ foot: stance.foot, contactIndex, firstIndex: Math.max(0, firstIndex), slipM, peakM });
  }
  return reports;
}

/** Body displacement of a track at a clip time, linearly interpolated. */
export function sampleSoleTrack(track: SoleTrack, timeS: number): [number, number] {
  const rate = track.sampleRate > 0 ? track.sampleRate : 1;
  const raw = clamp(timeS * rate, 0, track.sampleCount - 1);
  const before = Math.floor(raw);
  const after = Math.min(track.sampleCount - 1, before + 1);
  const ratio = raw - before;
  const x = (track.x[before] ?? 0) + ((track.x[after] ?? 0) - (track.x[before] ?? 0)) * ratio;
  const y = (track.y[before] ?? 0) + ((track.y[after] ?? 0) - (track.y[before] ?? 0)) * ratio;
  return [x, y];
}

/** Inputs of the sole track solve. */
export interface SoleTrackInput {
  analysis: AnalysisResult;
  /** Measured body velocity at the clip start, world XY, m/s. */
  initialVelocity: readonly [number, number];
  /**
   * Weight of the acceleration regularizer, unitless.
   *
   * A small weight follows every contact-point demand, including the ones a rolling foot produces.
   * A larger weight keeps the body on a smoother speed profile: the track then leaves more residual
   * but asks the drive rows for an acceleration they can deliver. The generator searches this
   * trade-off on the replayed slip.
   */
  smoothingWeight?: number;
}

/**
 * Solve the body motion that keeps every loaded contact point planted.
 *
 * The first pass reads each foot's least-moving point against the measured entry speed; later
 * passes re-read the points against the trajectory just solved. Every pass is one weighted least
 * squares over the whole clip, so a single noisy frame drags the trajectory by its own weight only
 * and a double support is a shared fit rather than two independent demands.
 */
export function buildSoleTrack(input: SoleTrackInput): SoleTrack | null {
  const { analysis } = input;
  const series = analysis.series;
  const sampleCount = series.sampleCount;
  const sampleRate = series.sampleRate > 0 ? series.sampleRate : 1;
  const dt = 1 / sampleRate;
  if (sampleCount < 2) return null;
  const loop = analysis.loop.mode === "loop";
  const pointsByFoot: Record<Foot, GroundPoints> = {
    left: groundPointsOf(analysis, "left"),
    right: groundPointsOf(analysis, "right"),
  };
  const entryX = Number.isFinite(input.initialVelocity[0]) ? input.initialVelocity[0] : 0;
  const entryY = Number.isFinite(input.initialVelocity[1]) ? input.initialVelocity[1] : 0;
  const unknownCount = sampleCount - 1;
  if (unknownCount <= 0) return null;
  // Unknown layout: frame k (1..sampleCount-1) at index k - 1; frame 0 is the fixed origin.
  const rowIndex = (frame: number): number => frame - 1;
  // A plant that has just landed is still rolling into place, so its ground point is not the floor
  // yet and its demand must not pull the body. Weight each foot by how settled its current plant
  // is: an established plant sets the body, and the landing limb reports its own reseat instead.
  const smoothingWeight = Number.isFinite(input.smoothingWeight)
    ? Math.max(1e-6, input.smoothingWeight as number)
    : SMOOTHNESS_WEIGHT;
  const settleRamp = Math.max(1, Math.round(sampleRate * SETTLE_RAMP_S));
  const plantStart: Record<Foot, Int32Array> = {
    left: new Int32Array(sampleCount).fill(-1),
    right: new Int32Array(sampleCount).fill(-1),
  };
  const plantEnd: Record<Foot, Int32Array> = {
    left: new Int32Array(sampleCount).fill(-1),
    right: new Int32Array(sampleCount).fill(-1),
  };
  const plantAgeIn: Record<Foot, Int32Array> = {
    left: new Int32Array(sampleCount),
    right: new Int32Array(sampleCount),
  };
  const plantAgeOut: Record<Foot, Int32Array> = {
    left: new Int32Array(sampleCount),
    right: new Int32Array(sampleCount),
  };
  for (const stance of logicalContacts(analysis.contacts)) {
    const lengths = stance.fragments.map((fragment) => Math.max(1, fragment.endIndex - fragment.startIndex + 1));
    const total = lengths.reduce((sum, length) => sum + length, 0);
    let before = 0;
    stance.fragments.forEach((fragment, fragmentIndex) => {
      const start = Math.max(0, fragment.startIndex);
      const end = Math.min(sampleCount - 1, fragment.endIndex);
      const after = Math.max(0, total - before - (lengths[fragmentIndex] ?? 1));
      for (let index = start; index <= end; index += 1) {
        plantStart[stance.foot][index] = start;
        plantEnd[stance.foot][index] = end;
        // A wrapped stance keeps its age across the seam: the head fragment is the continuation
        // of the tail plant, so it is already settled when the clip starts.
        plantAgeIn[stance.foot][index] = before + (index - start);
        plantAgeOut[stance.foot][index] = after + (end - index);
      }
      before += lengths[fragmentIndex] ?? 1;
    });
  }
  const plantWeight = (foot: Foot, index: number): number => {
    if ((plantStart[foot][index] ?? -1) < 0) return 0;
    const entering = Math.min(1, SETTLE_FLOOR + (plantAgeIn[foot][index] ?? 0) / settleRamp);
    const leaving = Math.min(1, SETTLE_FLOOR + (plantAgeOut[foot][index] ?? 0) / settleRamp);
    return Math.max(SETTLE_FLOOR, Math.min(entering, leaving));
  };
  const demands: Array<{ left: [number, number] | null; right: [number, number] | null }> = [];
  const guessX = new Float64Array(sampleCount);
  const guessY = new Float64Array(sampleCount);
  for (let index = 0; index < sampleCount; index += 1) {
    guessX[index] = entryX * dt;
    guessY[index] = entryY * dt;
  }
  let solutionX: Float64Array = new Float64Array(sampleCount);
  let solutionY: Float64Array = new Float64Array(sampleCount);
  for (let pass = 0; pass < SELECTION_PASSES; pass += 1) {
    demands.length = 0;
    for (let index = 0; index + 1 < sampleCount; index += 1) {
      const entry: { left: [number, number] | null; right: [number, number] | null } = { left: null, right: null };
      for (const foot of FEET) {
        const candidates = candidateDemands(analysis, foot, pointsByFoot[foot], index);
        if (candidates === null) continue;
        entry[foot] = pickDemand(candidates, guessX[index] ?? 0, guessY[index] ?? 0);
      }
      demands.push(entry);
    }
    const matrix = new BandMatrix(unknownCount);
    const rhsX = new Float64Array(unknownCount);
    const rhsY = new Float64Array(unknownCount);
    const hasDemand = demands.map((entry) => entry.left !== null || entry.right !== null);
    for (let index = 0; index + 1 < sampleCount; index += 1) {
      const entry = demands[index];
      if (entry === undefined) continue;
      // A double support has to satisfy two feet; the settled plant carries more of the body than
      // the limb still landing, so the shared fit follows the floor instead of averaging a reseat in.
      const demandTerms: Array<[number, number]> = [];
      if (index >= 1) demandTerms.push([rowIndex(index), -1]);
      demandTerms.push([rowIndex(index + 1), 1]);
      for (const foot of FEET) {
        const demand = entry[foot];
        if (demand === null) continue;
        // In single support the loaded foot defines the body, however fresh its plant is: nothing
        // else can. The settling weight only decides which limb leads a double support.
        const weight = entry.left !== null && entry.right !== null ? plantWeight(foot, index) : 1;
        if (!(weight > 0)) continue;
        matrix.add(demandTerms, weight);
        matrix.addRhs(rhsX, demandTerms, demand[0], weight);
        matrix.addRhs(rhsY, demandTerms, demand[1], weight);
      }
      // A step with no demand keeps the body speed: the flight between plants, and the one step
      // on each side of it where a plant opens or closes. The opening step and the first drive
      // step of the next plant must both be tied, or the flight speed is a free variable.
      const held = hasDemand[index] !== true || (index > 0 && hasDemand[index - 1] !== true);
      if (held) {
        const holdTerms: Array<[number, number]> = [];
        if (index - 1 >= 1) holdTerms.push([rowIndex(index - 1), 1]);
        if (index >= 1) holdTerms.push([rowIndex(index), -2]);
        holdTerms.push([rowIndex(index + 1), 1]);
        matrix.add(holdTerms, FLIGHT_HOLD_WEIGHT);
      }
    }
    for (let index = 1; index + 1 < sampleCount; index += 1) {
      const smoothTerms: Array<[number, number]> = [];
      if (index - 1 >= 1) smoothTerms.push([rowIndex(index - 1), 1]);
      if (index >= 1) smoothTerms.push([rowIndex(index), -2]);
      smoothTerms.push([rowIndex(index + 1), 1]);
      matrix.add(smoothTerms, smoothingWeight);
    }
    // The entry anchor is the measured clip-start speed. A loop needs it only as a weak prior,
    // because the seam speed is what closes the cycle.
    const anchorWeight = loop ? ENTRY_ANCHOR_WEIGHT_LOOP : ENTRY_ANCHOR_WEIGHT_ONCE;
    const anchorTerms: Array<[number, number]> = [[rowIndex(1), 1]];
    matrix.add(anchorTerms, anchorWeight);
    for (let index = 0; index < unknownCount; index += 1) matrix.main[index] = (matrix.main[index] ?? 0) + RIDGE;
    if (!matrix.factor()) return null;
    const solveFrames = (rhs: Float64Array, seamMps: number): Float64Array | null => {
      const entryRhs = new Float64Array(rhs);
      matrix.addRhs(entryRhs, anchorTerms, seamMps * dt, anchorWeight);
      const solved = matrix.solve(entryRhs);
      if (solved === null) return null;
      const frames = new Float64Array(sampleCount);
      for (let frame = 1; frame < sampleCount; frame += 1) frames[frame] = solved[rowIndex(frame)] ?? 0;
      return frames;
    };
    const seamSpeedOf = (frames: Float64Array): number =>
      ((frames[sampleCount - 1] ?? 0) - (frames[sampleCount - 2] ?? 0)) / dt;
    if (loop) {
      const zeroX = solveFrames(rhsX, 0);
      const oneX = solveFrames(rhsX, 1);
      const zeroY = solveFrames(rhsY, 0);
      const oneY = solveFrames(rhsY, 1);
      if (zeroX === null || oneX === null || zeroY === null || oneY === null) return null;
      const baseX = seamSpeedOf(zeroX);
      const slopeX = seamSpeedOf(oneX) - baseX;
      const baseY = seamSpeedOf(zeroY);
      const slopeY = seamSpeedOf(oneY) - baseY;
      // Minimize (base + z * slope - z)² + rho (z - entry)²: the closure picks the seam speed
      // when the cycle constrains it, and the measured entry speed picks it when the seam falls
      // in flight and the closure alone would leave the speed undetermined.
      const seamOf = (base: number, slope: number, entry: number): number => {
        const span = 1 - slope;
        return ((base * span) + (SEAM_PRIOR_WEIGHT * entry)) / ((span * span) + SEAM_PRIOR_WEIGHT);
      };
      const seamX = seamOf(baseX, slopeX, entryX);
      const seamY = seamOf(baseY, slopeY, entryY);
      solutionX = new Float64Array(sampleCount);
      solutionY = new Float64Array(sampleCount);
      for (let frame = 1; frame < sampleCount; frame += 1) {
        const x0 = zeroX[frame] ?? 0;
        const x1 = oneX[frame] ?? 0;
        const y0 = zeroY[frame] ?? 0;
        const y1 = oneY[frame] ?? 0;
        solutionX[frame] = x0 + seamX * (x1 - x0);
        solutionY[frame] = y0 + seamY * (y1 - y0);
      }
    } else {
      const framesX = solveFrames(rhsX, entryX);
      const framesY = solveFrames(rhsY, entryY);
      if (framesX === null || framesY === null) return null;
      solutionX = framesX;
      solutionY = framesY;
    }
    for (let index = 0; index + 1 < sampleCount; index += 1) {
      guessX[index] = (solutionX[index + 1] ?? 0) - (solutionX[index] ?? 0);
      guessY[index] = (solutionY[index + 1] ?? 0) - (solutionY[index] ?? 0);
    }
  }

  const vx = new Float64Array(sampleCount);
  const vy = new Float64Array(sampleCount);
  for (let index = 0; index + 1 < sampleCount; index += 1) {
    vx[index] = ((solutionX[index + 1] ?? 0) - (solutionX[index] ?? 0)) / dt;
    vy[index] = ((solutionY[index + 1] ?? 0) - (solutionY[index] ?? 0)) / dt;
  }
  vx[sampleCount - 1] = vx[sampleCount - 2] ?? 0;
  vy[sampleCount - 1] = vy[sampleCount - 2] ?? 0;
  const ax = new Float64Array(sampleCount);
  const ay = new Float64Array(sampleCount);
  for (let index = 0; index + 1 < sampleCount; index += 1) {
    ax[index] = ((vx[index + 1] ?? 0) - (vx[index] ?? 0)) / dt;
    ay[index] = ((vy[index + 1] ?? 0) - (vy[index] ?? 0)) / dt;
  }
  ax[sampleCount - 1] = ax[sampleCount - 2] ?? 0;
  ay[sampleCount - 1] = ay[sampleCount - 2] ?? 0;
  const track: SoleTrack = {
    sampleCount,
    sampleRate,
    x: solutionX,
    y: solutionY,
    vx,
    vy,
    ax,
    ay,
    cycleDisplacement: [solutionX[sampleCount - 1] ?? 0, solutionY[sampleCount - 1] ?? 0],
    soleSlipM: [],
    peakResidualM: 0,
  };
  const samples = measureSoleSlip(analysis, (timeS) => sampleSoleTrack(track, timeS));
  track.soleSlipM = samples.map((sample) => sample.slipM);
  track.peakResidualM = samples.reduce((peak, sample) => Math.max(peak, sample.peakM), 0);
  return track;
}
