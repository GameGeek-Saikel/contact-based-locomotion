import type { AnalysisResult } from "../../types/analysis";
import type { Foot } from "../../types/common";
import type { AnimationProfile, BindingMeasure, ContactSegment, DeliveryShape } from "../../types/profile";
import { interpolateScalar } from "../analysis/series";
import { logicalContacts } from "../analysis/loop";
import { shapeCumulative, shapeHasReverseLobe, validateShape } from "../profile/shape";
import {
  buildIntervals,
  buildPreviewDriveTrack,
  buildReferenceBodyTrack,
  intervalTickWindow,
  samplePreviewDrive,
  sampleReferenceBody,
  MIN_STEP_S,
  type PreviewDriveTrack,
  type ReferenceBodyTrack,
} from "../simulation/drivePreview";
import type { SlipContactTarget, SlipProbeWitness } from "./contactFit";

/** Generator replay rate; the plant map is discrete. */
export const SLIP_FIT_TICK_RATE_HZ = 60;
/** Per-keyframe slip the iteration targets, m. */
export const DEFAULT_TARGET_SLIP_M = 0.005;
/** Exact replays one fit may spend. */
const MAX_EVALUATIONS = 480;
/** Coordinate-descent passes over the rows. */
const MAX_PASSES = 4;
/**
 * Weight of the travel-axis prior, m per (m/s) of lateral impulse.
 *
 * A lateral lobe is legitimate when it pins a turning plant, but a straight gait must not rotate
 * its rows toward probe noise. The prior costs 2 cm for every 1 m/s of lateral impulse, far above
 * the 5 mm slip target on a clean straight clip and small against a real lateral demand.
 */
const AXIS_PRIOR_M = 0.02;
/** Residual floor of the reweighted passes, m. */
const IRLS_FLOOR_M = 1e-3;
/** Weight of the measured cycle displacement in the weighted equations. */
const CYCLE_TARGET_WEIGHT = 2;
/** Reweighted least-squares passes that push the worst keyframes down. */
const IRLS_PASSES = 3;
/** Ridge added to the normal matrix so a redundant row cannot make it singular. */
const RIDGE = 1e-6;
/** Smallest share of the strongest row a fit may keep, so no leg is disabled. */
const MIN_ROW_SHARE = 0.05;

/**
 * Delivery shapes the search starts from.
 *
 * Each is an eight-sample signed cumulative: a constant delivery, delayed ramps, front-loaded
 * pushes, and shapes whose leading lobe gives impulse back before the push.
 */
const SHAPE_VARIANTS: readonly DeliveryShape[] = [
  [0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1],
  [0.0446, 0.1786, 0.399, 0.6154, 0.7837, 0.9038, 0.976, 1],
  [0.0313, 0.125, 0.2813, 0.5, 0.7188, 0.875, 0.9688, 1],
  [0.024, 0.0962, 0.2163, 0.3846, 0.601, 0.8214, 0.9554, 1],
  [0.3571, 0.7143, 1, 1, 1, 1, 1, 1],
  [0.25, 0.5, 0.75, 1, 1, 1, 1, 1],
  [0.1923, 0.3846, 0.5769, 0.7692, 0.9615, 1, 1, 1],
  [0.1859, 0.3499, 0.4947, 0.6225, 0.7352, 0.8347, 0.9225, 1],
  [0.2558, 0.4551, 0.6102, 0.7311, 0.8252, 0.8985, 0.9555, 1],
  [0.4008, 0.6439, 0.7914, 0.8808, 0.935, 0.9679, 0.9879, 1],
  [-0.0714, -0.1429, -0.1615, 0.0308, 0.2231, 0.4154, 0.6077, 0.8],
  [-0.1786, -0.3571, -0.4615, -0.2692, -0.0769, 0.1154, 0.3077, 0.5],
  [-0.2857, -0.5714, -0.7615, -0.5692, -0.3769, -0.1846, 0.0077, 0.2],
  [-0.1364, -0.2727, -0.4091, -0.5455, -0.4333, -0.1556, 0.1222, 0.4],
];

/** One contact row the fit may author. */
export interface SlipFitRowInput {
  foot: Foot;
  contactIndex: number;
  /** Every keyframe of this contact with its touchdown pins. */
  target: SlipContactTarget;
  /** Profile-frame unit axis the row follows, character frame. */
  axis: [number, number];
  /** Onset seed, s. */
  onset: number;
  /** Largest onset the row may use, s. */
  maxOnset: number;
  /** Delivery shape seed. */
  shape: DeliveryShape;
}

/** Inputs of one row-set slip fit. */
export interface SlipFitInput {
  analysis: AnalysisResult;
  mass: number;
  /** True for a loop; its cycle must close and its rows must carry one periodic orbit. */
  loop: boolean;
  rows: SlipFitRowInput[];
  /** Measured body displacement over one cycle or the whole clip, world XY, m. */
  cycleTarget: [number, number] | null;
  /** Measured body velocity at the clip start, world XY, m/s. */
  initialVelocity: [number, number];
  /** Travel axis the body reference follows, world XY; null measures it from the clip. */
  direction?: readonly [number, number] | null;
  tickRateHz?: number;
  /** Per-keyframe slip the iteration targets, m. */
  targetSlipM?: number;
  /** Exact replays the fit may spend. */
  maxEvaluations?: number;
  /** Add the body-speed smoothness term; the walk role opts in, jog and one-shot fits do not. */
  speedSmooth?: boolean;
}

/** Fitted values of one row. */
export interface SlipFitRow {
  foot: Foot;
  contactIndex: number;
  onset: number;
  /** Character-frame impulse vector, N·s. */
  impulse: [number, number];
  shape: DeliveryShape;
}

/** Per-contact slip of one fitted row set. */
export interface SlipContactReport {
  part: Foot;
  contactIndex: number;
  /** Keyframes of the contact. */
  keyframes: number;
  /** Largest per-keyframe slip over the grounded probes, m. */
  maxSlipM: number;
  /** Mean per-keyframe slip, m. */
  meanSlipM: number;
}

/** How a row set was selected. */
export type SlipFitMode = "pinned" | "variance";

/** Slip diagnostics of one generated animation. */
export interface SlipFitReport {
  /** `pinned` when every keyframe reached the target; `variance` otherwise. */
  mode: SlipFitMode;
  /** Target the iteration used, m. */
  targetSlipM: number;
  /** Largest per-keyframe slip of the selected rows, m. */
  maxSlipM: number;
  /** Mean per-contact slip of the selected rows, m. */
  meanSlipM: number;
  /** Largest accumulated sole residual over one stance under the replay, m. */
  visibleSlipM: number;
  /** Largest deviation of the replay body speed from its cycle-start speed, m/s. */
  maxSpeedDeviationMps: number;
  /** Largest probe slip the measured reference body path leaves by itself, m. */
  sourceMaxSlipM: number;
  /** Whole-body displacement relative error, unitless. */
  bodyRelativeError: number;
  /** Per-contact slip. */
  contacts: SlipContactReport[];
  /** Exact replays the fit spent. */
  evaluations: number;
}

/** Output of one row-set slip fit. */
export interface SlipFitResult {
  rows: SlipFitRow[];
  report: SlipFitReport;
  /** Body displacement the fitted rows accumulate, world XY, m. */
  cycleDisplacement: [number, number];
}

/** Onset and force shape of one row; the impulse is solved per candidate. */
interface FitStructure {
  onset: number;
  shape: DeliveryShape;
}

/**
 * Per-sample velocity and displacement response of one row.
 *
 * The profile-frame x and y impulses are independent channels (`vx`/`px` answer the x lobe and
 * `vy`/`py` the right lobe), so the joint solve stays linear in the authored vector.
 */
interface RowResponse {
  vx: Float64Array;
  vy: Float64Array;
  px: Float64Array;
  py: Float64Array;
}

/** The plant schedule of one candidate row set, resolved to a linear response. */
interface FitBasis {
  tickRateHz: number;
  durationS: number;
  sampleCount: number;
  responses: RowResponse[];
}

/** One linear equation of the joint solve: `a · x + r0 = 0`. */
interface LinearEquation {
  a: Float64Array;
  r0: number;
  /** Weight before the reweighted passes. */
  baseWeight: number;
  weight: number;
  /** Contact the equation belongs to; -1 for the closure, target, and prior rows. */
  contact: number;
}

/** One evaluated row set. */
interface FitCandidate {
  structures: FitStructure[];
  rows: SlipFitRow[];
  maxSlipM: number;
  meanSlipM: number;
  /** Largest accumulated sole residual over one stance under the replay, m. */
  visibleSlipM: number;
  /** Mean accumulated sole residual over the stances, m. */
  visibleMeanM: number;
  contacts: SlipContactReport[];
  cycleDisplacement: [number, number];
  bodyRelativeError: number;
  closureMps: number;
  feasible: boolean;
  /** Sum of the per-contact absolute errors plus the relative body displacement error. */
  jointScore: number;
  /** Spread of the per-contact mean error; the fallback selects the smallest. */
  variance: number;
  /** Joint score plus the distance still above the slip target. */
  searchScore: number;
  /** Largest deviation of the replay body speed from its cycle-start speed, m/s. */
  maxSpeedDeviationMps: number;
}

/** Empty binding the fit passes to the preview replay; the replay reads only the contacts. */
const EMPTY_BINDING: BindingMeasure = {
  patternRegime: "walk",
  strideM: 1,
  cadenceMaxHz: 1,
  stanceWindowS: 0.5,
  solePointCount: 1,
  contactIndices: { left: [], right: [] },
};

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

function clamp01(value: number): number {
  return clamp(value, 0, 1);
}

function round2(value: number): number {
  return Number.isFinite(value) ? Math.round(value * 100) / 100 : 0;
}

function copyShape(shape: readonly number[]): DeliveryShape {
  return [...shape];
}

/** Sample one response channel at a cycle time, linearly between ticks. */
function sampleChannel(channel: Float64Array, basis: FitBasis, timeS: number): [number, number] {
  const last = basis.sampleCount - 1;
  const raw = clamp(timeS * basis.tickRateHz, 0, last);
  const before = Math.floor(raw);
  const after = Math.min(last, before + 1);
  const ratio = raw - before;
  const ax = channel[before * 2] ?? 0;
  const ay = channel[before * 2 + 1] ?? 0;
  const bx = channel[after * 2] ?? ax;
  const by = channel[after * 2 + 1] ?? ay;
  return [ax + (bx - ax) * ratio, ay + (by - ay) * ratio];
}

/**
 * Resolve one candidate row set to the per-row impulse response the joint solve needs.
 *
 * The plants, their half-open tick windows, their onset clock, and the yaw at the enable tick are
 * the ones the preview replay uses. The shape share is accumulated per tick, so the response is
 * linear in the row impulse and the seam plant keeps the pre-cycle share the replay delivers.
 */
function buildBasis(
  analysis: AnalysisResult,
  structures: readonly FitStructure[],
  rows: readonly SlipFitRowInput[],
  loop: boolean,
  tickRateHz: number,
  reference: ReferenceBodyTrack | null,
): FitBasis | null {
  const series = analysis.series;
  const durationS = series.times[series.sampleCount - 1] ?? 0;
  if (!(durationS > 0) || !(tickRateHz > 0)) return null;
  const stepS = 1 / tickRateHz;
  const tickCount = Math.max(1, Math.ceil(durationS / stepS - 1e-9));
  const sampleCount = tickCount + 1;
  const contacts: ContactSegment[] = rows.map((row, index) => ({
    id: "fit-" + index,
    part: row.foot,
    contactIndex: row.contactIndex,
    onset: structures[index]?.onset ?? 0,
    impulse: [1, 0, 0],
    friction: 1,
    shape: structures[index]?.shape ?? copyShape([1]),
  }));
  const animation: AnimationProfile = {
    id: "fit",
    animId: analysis.clipName,
    role: "custom",
    contacts,
    binding: EMPTY_BINDING,
    note: "",
  };
  const intervals = buildIntervals(analysis, animation, durationS, loop, reference);
  if (intervals.length === 0) return null;
  const responses: RowResponse[] = rows.map(() => ({
    vx: new Float64Array(sampleCount * 2),
    vy: new Float64Array(sampleCount * 2),
    px: new Float64Array(sampleCount * 2),
    py: new Float64Array(sampleCount * 2),
  }));
  for (const interval of intervals) {
    const rowIndex = rows.findIndex(
      (row) => row.foot === interval.foot && row.contactIndex === interval.contactIndex,
    );
    if (rowIndex < 0) continue;
    const structure = structures[rowIndex];
    const response = responses[rowIndex];
    if (structure === undefined || response === undefined) continue;
    const window = intervalTickWindow(interval.startS, interval.endS, tickRateHz);
    const onsetTicks = Math.ceil(Math.max(0, structure.onset) * tickRateHz - 1e-9);
    const enableTimeS = (window.startTick + onsetTicks) / tickRateHz;
    const releaseTimeS = window.endTick / tickRateHz;
    const driveWindow = releaseTimeS - enableTimeS;
    if (!(driveWindow > MIN_STEP_S)) continue;
    let enableTick = -1;
    for (let tick = Math.max(0, window.startTick); tick < tickCount; tick += 1) {
      const timeS = tick / tickRateHz;
      const tickStep = Math.min(stepS, durationS - timeS);
      if (!(tickStep > MIN_STEP_S)) break;
      if (timeS + tickStep + MIN_STEP_S >= enableTimeS) {
        enableTick = tick;
        break;
      }
    }
    if (enableTick < 0) continue;
    const enableStep = Math.min(stepS, durationS - enableTick / tickRateHz);
    const midpoint = enableTick / tickRateHz + enableStep * 0.5;
    const yawTime = loop
      ? ((midpoint % durationS) + durationS) % durationS
      : clamp(midpoint, 0, durationS);
    const yaw = interpolateScalar(series.rootYaw, series, yawTime);
    const cos = Math.cos(yaw);
    const sin = Math.sin(yaw);
    // A stance that wraps the seam has already spent part of its window before time zero. The
    // replay starts that plant at its pre-cycle share, not at zero, so the basis must too; otherwise
    // every wrapped row over-delivers its head share and the loop no longer closes.
    const elapsedBeforeCycle = Math.max(0, -enableTimeS);
    const startShare = clamp01(elapsedBeforeCycle / driveWindow);
    let previous = shapeCumulative(structure.shape, startShare);
    const endTick = Math.min(tickCount, window.endTick);
    for (let tick = enableTick; tick < endTick; tick += 1) {
      const timeS = tick / tickRateHz;
      const tickStep = Math.min(stepS, durationS - timeS);
      if (!(tickStep > MIN_STEP_S)) break;
      if (releaseTimeS <= timeS + MIN_STEP_S) break;
      const u = clamp01((timeS + tickStep - enableTimeS) / driveWindow);
      const fraction = shapeCumulative(structure.shape, u);
      const share = fraction - previous;
      previous = fraction;
      const sample = tick + 1;
      response.vx[sample * 2] = (response.vx[sample * 2] ?? 0) + share * cos;
      response.vx[sample * 2 + 1] = (response.vx[sample * 2 + 1] ?? 0) + share * sin;
      response.vy[sample * 2] = (response.vy[sample * 2] ?? 0) - share * sin;
      response.vy[sample * 2 + 1] = (response.vy[sample * 2 + 1] ?? 0) + share * cos;
    }
  }
  for (const response of responses) {
    const channels: ReadonlyArray<readonly [Float64Array, Float64Array]> = [
      [response.vx, response.px],
      [response.vy, response.py],
    ];
    // A plant contributes a share on one tick; the body keeps the velocity it reached. Cumulative
    // summing first is what makes the response a held velocity rather than a per-tick spike.
    for (let sample = 1; sample < sampleCount; sample += 1) {
      for (const [velocity] of channels) {
        velocity[sample * 2] = (velocity[sample * 2] ?? 0) + (velocity[(sample - 1) * 2] ?? 0);
        velocity[sample * 2 + 1] = (velocity[sample * 2 + 1] ?? 0) + (velocity[(sample - 1) * 2 + 1] ?? 0);
      }
    }
    for (let tick = 0; tick < tickCount; tick += 1) {
      const timeS = tick / tickRateHz;
      const tickStep = Math.min(stepS, durationS - timeS);
      const next = tick + 1;
      for (const [velocity, displacement] of channels) {
        displacement[next * 2] = (displacement[tick * 2] ?? 0) +
          ((velocity[next * 2] ?? 0) + (velocity[tick * 2] ?? 0)) * 0.5 * tickStep;
        displacement[next * 2 + 1] = (displacement[tick * 2 + 1] ?? 0) +
          ((velocity[next * 2 + 1] ?? 0) + (velocity[tick * 2 + 1] ?? 0)) * 0.5 * tickStep;
      }
    }
  }
  return { tickRateHz, durationS, sampleCount, responses };
}

/** Solve `a · x + r0 = 0` over every equation, weighted, with a small ridge. */
function solveNormalEquations(equations: readonly LinearEquation[], unknownCount: number): Float64Array | null {
  const matrix = new Float64Array(unknownCount * unknownCount);
  const rhs = new Float64Array(unknownCount);
  for (const equation of equations) {
    const weight = equation.weight * equation.weight;
    for (let row = 0; row < unknownCount; row += 1) {
      const coefficient = equation.a[row] ?? 0;
      if (coefficient === 0) continue;
      rhs[row] = (rhs[row] ?? 0) - weight * coefficient * equation.r0;
      for (let column = row; column < unknownCount; column += 1) {
        matrix[row * unknownCount + column] = (matrix[row * unknownCount + column] ?? 0) +
          weight * coefficient * (equation.a[column] ?? 0);
      }
    }
  }
  for (let row = 0; row < unknownCount; row += 1) {
    for (let column = 0; column < row; column += 1) {
      matrix[row * unknownCount + column] = matrix[column * unknownCount + row] ?? 0;
    }
    matrix[row * unknownCount + row] = (matrix[row * unknownCount + row] ?? 0) + RIDGE;
  }
  for (let column = 0; column < unknownCount; column += 1) {
    let pivot = column;
    let best = Math.abs(matrix[column * unknownCount + column] ?? 0);
    for (let row = column + 1; row < unknownCount; row += 1) {
      const value = Math.abs(matrix[row * unknownCount + column] ?? 0);
      if (value > best) {
        best = value;
        pivot = row;
      }
    }
    if (!(best > 1e-12)) return null;
    if (pivot !== column) {
      for (let index = 0; index < unknownCount; index += 1) {
        const swap = matrix[column * unknownCount + index] ?? 0;
        matrix[column * unknownCount + index] = matrix[pivot * unknownCount + index] ?? 0;
        matrix[pivot * unknownCount + index] = swap;
      }
      const swap = rhs[column] ?? 0;
      rhs[column] = rhs[pivot] ?? 0;
      rhs[pivot] = swap;
    }
    const diagonal = matrix[column * unknownCount + column] ?? 0;
    for (let index = column; index < unknownCount; index += 1) {
      matrix[column * unknownCount + index] = (matrix[column * unknownCount + index] ?? 0) / diagonal;
    }
    rhs[column] = (rhs[column] ?? 0) / diagonal;
    for (let row = 0; row < unknownCount; row += 1) {
      if (row === column) continue;
      const factor = matrix[row * unknownCount + column] ?? 0;
      if (factor === 0) continue;
      for (let index = column; index < unknownCount; index += 1) {
        matrix[row * unknownCount + index] = (matrix[row * unknownCount + index] ?? 0) -
          factor * (matrix[column * unknownCount + index] ?? 0);
      }
      rhs[row] = (rhs[row] ?? 0) - factor * (rhs[column] ?? 0);
    }
  }
  for (let index = 0; index < unknownCount; index += 1) {
    if (!Number.isFinite(rhs[index] ?? Number.NaN)) return null;
  }
  return rhs;
}

/** Solve the system, reweighting the worst keyframes so the maximum slip is pushed down. */
function solveWithReweighting(
  equations: LinearEquation[],
  constraints: readonly FitConstraint[],
  unknownCount: number,
): Float64Array | null {
  let solution: Float64Array | null = null;
  for (let pass = 0; pass < IRLS_PASSES; pass += 1) {
    solution = solveConstrained(equations, constraints, unknownCount) ??
      solveNormalEquations(equations, unknownCount);
    if (solution === null) return null;
    if (pass === IRLS_PASSES - 1) break;
    const residuals = new Float64Array(equations.length);
    let worst = 0;
    equations.forEach((equation, index) => {
      if (equation.contact < 0) return;
      let residual = equation.r0;
      for (let unknown = 0; unknown < unknownCount; unknown += 1) {
        residual += (equation.a[unknown] ?? 0) * (solution?.[unknown] ?? 0);
      }
      residuals[index] = residual;
      worst = Math.max(worst, Math.abs(residual));
    });
    const scale = Math.max(IRLS_FLOOR_M, worst);
    equations.forEach((equation, index) => {
      if (equation.contact < 0) return;
      const ratio = Math.abs(residuals[index] ?? 0) / scale;
      equation.weight = equation.baseWeight * (1 + ratio * ratio);
    });
  }
  return solution;
}

/** Build the joint linear system for one candidate structure set. */
function buildEquations(
  basis: FitBasis,
  targets: readonly SlipContactTarget[],
  loop: boolean,
  cycleTarget: [number, number] | null,
  initialVelocity: [number, number],
  rowCount: number,
): LinearEquation[] {
  const unknownCount = rowCount * 2 + (loop ? 2 : 0);
  const velocityIndex = rowCount * 2;
  const durationS = basis.durationS;
  const endOf = (channel: Float64Array): [number, number] => sampleChannel(channel, basis, durationS);
  const equations: LinearEquation[] = [];
  const endPx: Array<[number, number]> = [];
  const endPy: Array<[number, number]> = [];
  for (let rowIndex = 0; rowIndex < rowCount; rowIndex += 1) {
    const response = basis.responses[rowIndex];
    endPx.push(response === undefined ? [0, 0] : endOf(response.px));
    endPy.push(response === undefined ? [0, 0] : endOf(response.py));
  }
  if (cycleTarget !== null) {
    // The measured travel stays a weighted target, not an equality: forcing it exactly removes the
    // only freedom a loop has to follow its within-cycle speed profile. The report states the
    // remaining relative error.
    const targetX = new Float64Array(unknownCount);
    const targetY = new Float64Array(unknownCount);
    for (let rowIndex = 0; rowIndex < rowCount; rowIndex += 1) {
      const response = basis.responses[rowIndex];
      if (response === undefined) continue;
      const px = endOf(response.px);
      const py = endOf(response.py);
      targetX[rowIndex * 2] = px[0];
      targetX[rowIndex * 2 + 1] = py[0];
      targetY[rowIndex * 2] = px[1];
      targetY[rowIndex * 2 + 1] = py[1];
    }
    if (loop) {
      targetX[rowCount * 2] = durationS;
      targetY[rowCount * 2 + 1] = durationS;
      equations.push({ a: targetX, r0: -cycleTarget[0], baseWeight: CYCLE_TARGET_WEIGHT, weight: CYCLE_TARGET_WEIGHT, contact: -1 });
      equations.push({ a: targetY, r0: -cycleTarget[1], baseWeight: CYCLE_TARGET_WEIGHT, weight: CYCLE_TARGET_WEIGHT, contact: -1 });
    } else {
      equations.push({ a: targetX, r0: -cycleTarget[0] + initialVelocity[0] * durationS, baseWeight: CYCLE_TARGET_WEIGHT, weight: CYCLE_TARGET_WEIGHT, contact: -1 });
      equations.push({ a: targetY, r0: -cycleTarget[1] + initialVelocity[1] * durationS, baseWeight: CYCLE_TARGET_WEIGHT, weight: CYCLE_TARGET_WEIGHT, contact: -1 });
    }
  }
  targets.forEach((target, targetIndex) => {
    // The inverse targets the measured ground-versus-root displacement, one equation per keyframe.
    // The probe pins still define the tangent frame and the slip report, but a source that scuffs a
    // probe must not turn that scuff into the body's drive.
    const body = target.bodyDisplacement;
    const start = target.keyframes[0];
    if (body !== null && body !== undefined && body.length === target.keyframes.length && start !== undefined) {
      const weight = 1 / Math.sqrt(Math.max(1, target.keyframes.length - 1));
      const startCoeff = (rowIndex: number): { x: [number, number]; y: [number, number] } => {
        const response = basis.responses[rowIndex];
        if (response === undefined) return { x: [0, 0], y: [0, 0] };
        const endX = endPx[rowIndex] ?? [0, 0];
        const endY = endPy[rowIndex] ?? [0, 0];
        const x = sampleChannel(response.px, basis, start.timeS);
        const y = sampleChannel(response.py, basis, start.timeS);
        return {
          x: [x[0] + start.offset * endX[0], x[1] + start.offset * endX[1]],
          y: [y[0] + start.offset * endY[0], y[1] + start.offset * endY[1]],
        };
      };
      for (let index = 1; index < target.keyframes.length; index += 1) {
        const keyframe = target.keyframes[index];
        const targetBody = body[index];
        if (keyframe === undefined || targetBody === undefined) continue;
        const elapsed = (keyframe.timeS + keyframe.offset * durationS) -
          (start.timeS + start.offset * durationS);
        const rowX = new Float64Array(unknownCount);
        const rowY = new Float64Array(unknownCount);
        for (let rowIndex = 0; rowIndex < rowCount; rowIndex += 1) {
          const response = basis.responses[rowIndex];
          if (response === undefined) continue;
          const endX = endPx[rowIndex] ?? [0, 0];
          const endY = endPy[rowIndex] ?? [0, 0];
          const origin = startCoeff(rowIndex);
          const xNow = sampleChannel(response.px, basis, keyframe.timeS);
          const yNow = sampleChannel(response.py, basis, keyframe.timeS);
          rowX[rowIndex * 2] = xNow[0] + keyframe.offset * endX[0] - origin.x[0];
          rowX[rowIndex * 2 + 1] = yNow[0] + keyframe.offset * endY[0] - origin.y[0];
          rowY[rowIndex * 2] = xNow[1] + keyframe.offset * endX[1] - origin.x[1];
          rowY[rowIndex * 2 + 1] = yNow[1] + keyframe.offset * endY[1] - origin.y[1];
        }
        const fixedX = initialVelocity[0] * elapsed;
        const fixedY = initialVelocity[1] * elapsed;
        equations.push({ a: rowX, r0: fixedX - targetBody[0], baseWeight: weight, weight, contact: targetIndex });
        equations.push({ a: rowY, r0: fixedY - targetBody[1], baseWeight: weight, weight, contact: targetIndex });
      }
      return;
    }
    let witnesses = 0;
    for (const keyframe of target.keyframes) witnesses += keyframe.probes.length;
    if (witnesses === 0) return;
    const weight = 1 / Math.sqrt(witnesses);
    for (const keyframe of target.keyframes) {
      for (const witness of keyframe.probes) {
        const elapsed = (witness.cycleS + witness.offset * durationS) -
          (witness.pinCycleS + witness.pinOffset * durationS);
        const r0x = witness.x - witness.pinX + (loop ? 0 : initialVelocity[0] * elapsed);
        const r0y = witness.y - witness.pinY + (loop ? 0 : initialVelocity[1] * elapsed);
        const rowX = new Float64Array(unknownCount);
        const rowY = new Float64Array(unknownCount);
        // Every row moves the same body: the displacement the pin sees is the sum over all rows.
        for (let rowIndex = 0; rowIndex < rowCount; rowIndex += 1) {
          const response = basis.responses[rowIndex];
          if (response === undefined) continue;
          const endX = endPx[rowIndex] ?? [0, 0];
          const endY = endPy[rowIndex] ?? [0, 0];
          const xNow = sampleChannel(response.px, basis, witness.cycleS);
          const xPin = sampleChannel(response.px, basis, witness.pinCycleS);
          const yNow = sampleChannel(response.py, basis, witness.cycleS);
          const yPin = sampleChannel(response.py, basis, witness.pinCycleS);
          const span = witness.offset - witness.pinOffset;
          rowX[rowIndex * 2] = xNow[0] - xPin[0] + span * endX[0];
          rowX[rowIndex * 2 + 1] = yNow[0] - yPin[0] + span * endY[0];
          rowY[rowIndex * 2] = xNow[1] - xPin[1] + span * endX[1];
          rowY[rowIndex * 2 + 1] = yNow[1] - yPin[1] + span * endY[1];
        }
        if (loop) rowX[velocityIndex] = elapsed;
        equations.push({ a: rowX, r0: r0x, baseWeight: weight, weight, contact: targetIndex });
        if (loop) rowY[velocityIndex + 1] = elapsed;
        equations.push({ a: rowY, r0: r0y, baseWeight: weight, weight, contact: targetIndex });
      }
    }
  });
  return equations;
}

/** One equality the fitted rows must satisfy exactly. */
interface FitConstraint {
  a: Float64Array;
  /** `a · x = d`. */
  d: number;
}

/**
 * Hard constraints of one loop or one-shot.
 *
 * A loop closes its cycle and reaches its measured cycle displacement; a one-shot reaches its
 * measured travel. A soft weight on either lets the least squares trade them against the slip and
 * then replay at a speed the animation never had, so they are equalities.
 */
function buildConstraints(
  basis: FitBasis,
  rowCount: number,
  loop: boolean,
): FitConstraint[] {
  const constraints: FitConstraint[] = [];
  const unknownCount = rowCount * 2 + (loop ? 2 : 0);
  const durationS = basis.durationS;
  const endOf = (channel: Float64Array): [number, number] => sampleChannel(channel, basis, durationS);
  if (loop) {
    const closureX = new Float64Array(unknownCount);
    const closureY = new Float64Array(unknownCount);
    for (let rowIndex = 0; rowIndex < rowCount; rowIndex += 1) {
      const response = basis.responses[rowIndex];
      if (response === undefined) continue;
      const vx = endOf(response.vx);
      const vy = endOf(response.vy);
      closureX[rowIndex * 2] = vx[0];
      closureX[rowIndex * 2 + 1] = vy[0];
      closureY[rowIndex * 2] = vx[1];
      closureY[rowIndex * 2 + 1] = vy[1];
    }
    constraints.push({ a: closureX, d: 0 });
    constraints.push({ a: closureY, d: 0 });
  }
  return constraints;
}

/** Solve one dense linear system with partial pivoting; null when it is singular. */
function solveDense(matrix: Float64Array, rhs: Float64Array, size: number): Float64Array | null {
  const a = matrix;
  const b = rhs;
  for (let column = 0; column < size; column += 1) {
    let pivot = column;
    let best = Math.abs(a[column * size + column] ?? 0);
    for (let row = column + 1; row < size; row += 1) {
      const value = Math.abs(a[row * size + column] ?? 0);
      if (value > best) {
        best = value;
        pivot = row;
      }
    }
    if (!(best > 1e-12)) return null;
    if (pivot !== column) {
      for (let index = 0; index < size; index += 1) {
        const swap = a[column * size + index] ?? 0;
        a[column * size + index] = a[pivot * size + index] ?? 0;
        a[pivot * size + index] = swap;
      }
      const swap = b[column] ?? 0;
      b[column] = b[pivot] ?? 0;
      b[pivot] = swap;
    }
    const diagonal = a[column * size + column] ?? 0;
    for (let index = column; index < size; index += 1) a[column * size + index] = (a[column * size + index] ?? 0) / diagonal;
    b[column] = (b[column] ?? 0) / diagonal;
    for (let row = 0; row < size; row += 1) {
      if (row === column) continue;
      const factor = a[row * size + column] ?? 0;
      if (factor === 0) continue;
      for (let index = column; index < size; index += 1) {
        a[row * size + index] = (a[row * size + index] ?? 0) - factor * (a[column * size + index] ?? 0);
      }
      b[row] = (b[row] ?? 0) - factor * (b[column] ?? 0);
    }
  }
  for (let index = 0; index < size; index += 1) {
    if (!Number.isFinite(b[index] ?? Number.NaN)) return null;
  }
  return b;
}

/**
 * Minimize the weighted equations subject to the hard constraints.
 *
 * The KKT system solves the equality-constrained least squares in one dense pass; the row count is
 * at most four, so the extra multipliers are free. A singular system falls back to the unconstrained
 * solution of the same equations.
 */
function solveConstrained(
  equations: readonly LinearEquation[],
  constraints: readonly FitConstraint[],
  unknownCount: number,
): Float64Array | null {
  const size = unknownCount + constraints.length;
  const matrix = new Float64Array(size * size);
  const rhs = new Float64Array(size);
  for (const equation of equations) {
    const weight = equation.weight * equation.weight;
    for (let row = 0; row < unknownCount; row += 1) {
      const coefficient = equation.a[row] ?? 0;
      if (coefficient === 0) continue;
      rhs[row] = (rhs[row] ?? 0) - weight * coefficient * equation.r0;
      for (let column = row; column < unknownCount; column += 1) {
        matrix[row * size + column] = (matrix[row * size + column] ?? 0) + weight * coefficient * (equation.a[column] ?? 0);
      }
    }
  }
  for (let row = 0; row < unknownCount; row += 1) {
    for (let column = 0; column < row; column += 1) matrix[row * size + column] = matrix[column * size + row] ?? 0;
    matrix[row * size + row] = (matrix[row * size + row] ?? 0) + RIDGE;
  }
  constraints.forEach((constraint, index) => {
    const multiplier = unknownCount + index;
    for (let column = 0; column < unknownCount; column += 1) {
      const coefficient = constraint.a[column] ?? 0;
      matrix[column * size + multiplier] = coefficient;
      matrix[multiplier * size + column] = coefficient;
    }
    rhs[multiplier] = constraint.d;
  });
  const solution = solveDense(matrix, rhs, size);
  if (solution === null) return null;
  return solution.slice(0, unknownCount);
}

/** Add the travel-axis prior; one equation per row. */
function pushAxisPrior(equations: LinearEquation[], rows: readonly SlipFitRowInput[], unknownCount: number): void {
  rows.forEach((row, rowIndex) => {
    const a = new Float64Array(unknownCount);
    a[rowIndex * 2] = -row.axis[1];
    a[rowIndex * 2 + 1] = row.axis[0];
    equations.push({ a, r0: 0, baseWeight: AXIS_PRIOR_M, weight: AXIS_PRIOR_M, contact: -1 });
  });
}

/** Profile rows the preview replay consumes. The authored step is applied later by the caller. */
function toSegments(rows: readonly SlipFitRow[]): ContactSegment[] {
  return rows.map((row, index) => ({
    id: "fit-" + index,
    part: row.foot,
    contactIndex: row.contactIndex,
    onset: row.onset,
    impulse: [row.impulse[0], row.impulse[1], 0],
    friction: 1,
    shape: row.shape,
  }));
}

/** Slip of one witness against its pin under the simulated body displacement. */
function measureWitnessSlip(
  witness: SlipProbeWitness,
  displacement: readonly [number, number],
  pinDisplacement: readonly [number, number],
  cycleDisplacement: [number, number],
): number {
  const bodyX = displacement[0] - pinDisplacement[0] +
    (witness.offset - witness.pinOffset) * cycleDisplacement[0];
  const bodyY = displacement[1] - pinDisplacement[1] +
    (witness.offset - witness.pinOffset) * cycleDisplacement[1];
  return Math.hypot(witness.x - witness.pinX + bodyX, witness.y - witness.pinY + bodyY);
}

/**
 * Largest probe residual the measured reference body path leaves by itself.
 *
 * A row set that follows the measured body path cannot pin a probe better than this. A value
 * above the slip target is the animation's own probe inconsistency, not a fit failure.
 */
function measureSourceProbeSlip(
  reference: ReferenceBodyTrack,
  targets: readonly SlipContactTarget[],
): number {
  const cycle: [number, number] = reference.loop ? reference.cycleDisplacement : [0, 0];
  let maximum = 0;
  for (const target of targets) {
    for (const keyframe of target.keyframes) {
      for (const witness of keyframe.probes) {
        const now = sampleReferenceBody(reference, witness.cycleS);
        const pin = sampleReferenceBody(reference, witness.pinCycleS);
        if (now === null || pin === null) continue;
        const span = witness.offset - witness.pinOffset;
        maximum = Math.max(maximum, Math.hypot(
          witness.x - witness.pinX + now.displacement[0] - pin.displacement[0] + span * cycle[0],
          witness.y - witness.pinY + now.displacement[1] - pin.displacement[1] + span * cycle[1],
        ));
      }
    }
  }
  return maximum;
}

/**
 * Accumulated sole residual of every stance under a replay.
 *
 * Each frame contributes the distance the least-moving loaded material point still travels after
 * the replay displacement is removed — the same rule the viewport's slip label uses. The number is
 * a sum along the stance, so a body whose speed is slightly wrong cannot hide behind a bounded
 * position error at the keyframes.
 */
function measureVisibleSlip(
  analysis: AnalysisResult,
  track: PreviewDriveTrack,
): { max: number; mean: number } {
  const series = analysis.series;
  let max = 0;
  let total = 0;
  let count = 0;
  const visit = (foot: Foot, start: number, end: number): void => {
    const footSeries = series.feet[foot];
    const pointCount = footSeries.solePoints === undefined
      ? 1
      : Math.max(1, footSeries.solePointCount ?? 1);
    const values = footSeries.solePoints ?? footSeries.position;
    const stride = footSeries.solePoints === undefined ? 3 : pointCount * 3;
    let slip = 0;
    for (let index = Math.max(1, start + 1); index <= end; index += 1) {
      const before = samplePreviewDrive(track, series.times[index - 1] ?? 0);
      const after = samplePreviewDrive(track, series.times[index] ?? 0);
      if (before === null || after === null) continue;
      const bodyX = after.displacement[0] - before.displacement[0];
      const bodyY = after.displacement[1] - before.displacement[1];
      let best = Number.POSITIVE_INFINITY;
      for (let point = 0; point < pointCount; point += 1) {
        const baseBefore = (index - 1) * stride + point * 3;
        const baseAfter = index * stride + point * 3;
        const dx = (values[baseAfter] ?? 0) - (values[baseBefore] ?? 0) + bodyX;
        const dy = (values[baseAfter + 1] ?? 0) - (values[baseBefore + 1] ?? 0) + bodyY;
        const travel = Math.hypot(dx, dy);
        if (Number.isFinite(travel) && travel < best) best = travel;
      }
      if (Number.isFinite(best)) slip += best;
    }
    max = Math.max(max, slip);
    total += slip;
    count += 1;
  };
  for (const stance of logicalContacts(analysis.contacts)) {
    for (const fragment of stance.fragments) {
      visit(stance.foot, Math.max(0, fragment.startIndex), Math.min(series.sampleCount - 1, fragment.endIndex));
    }
  }
  return { max, mean: count > 0 ? total / count : 0 };
}

/** Replay one fitted row set and measure every keyframe slip. */
function evaluateRows(
  analysis: AnalysisResult,
  mass: number,
  loop: boolean,
  tickRateHz: number,
  rows: SlipFitRow[],
  targets: readonly SlipContactTarget[],
  initialVelocity: [number, number],
  cycleTarget: [number, number] | null,
  targetSlipM: number,
  speedWeight: number,
): FitCandidate | null {
  const animation: AnimationProfile = {
    id: "fit",
    animId: analysis.clipName,
    role: "custom",
    contacts: toSegments(rows),
    binding: EMPTY_BINDING,
    note: "",
  };
  // Score the same closed orbit the viewport replays. A loop is one periodic plant sequence, so
  // a single pass from the solved speed is not the cycle the kernel repeats; the periodic replay
  // is the quantity the designer sees.
  const track: PreviewDriveTrack | null = buildPreviewDriveTrack({
    analysis,
    animation,
    mass,
    tickRateHz,
    initialVelocity,
    periodic: loop,
  });
  if (track === null) return null;
  const visible = measureVisibleSlip(analysis, track);
  const cycleDisplacement: [number, number] = [track.cycleDisplacement[0], track.cycleDisplacement[1]];
  const contacts: SlipContactReport[] = [];
  let maxSlipM = 0;
  let meanTotal = 0;
  for (const target of targets) {
    let contactMax = 0;
    let contactSum = 0;
    let keyframes = 0;
    for (const keyframe of target.keyframes) {
      const sample = samplePreviewDrive(track, keyframe.timeS);
      let frameSlip = 0;
      for (const witness of keyframe.probes) {
        const pinSample = samplePreviewDrive(track, witness.pinCycleS);
        if (sample === null || pinSample === null) continue;
        const slip = measureWitnessSlip(
          witness, sample.displacement, pinSample.displacement, cycleDisplacement,
        );
        frameSlip = Math.max(frameSlip, slip);
      }
      contactMax = Math.max(contactMax, frameSlip);
      contactSum += frameSlip;
      keyframes += 1;
    }
    const contactMean = keyframes > 0 ? contactSum / keyframes : 0;
    contacts.push({
      part: target.foot,
      contactIndex: target.contactIndex,
      keyframes,
      maxSlipM: contactMax,
      meanSlipM: contactMean,
    });
    maxSlipM = Math.max(maxSlipM, contactMax);
    meanTotal += contactMean;
  }
  const meanSlipM = contacts.length > 0 ? meanTotal / contacts.length : 0;
  const targetLength = cycleTarget === null ? 0 : Math.hypot(cycleTarget[0], cycleTarget[1]);
  const bodyRelativeError = cycleTarget !== null && targetLength > 1e-6
    ? Math.hypot(cycleDisplacement[0] - cycleTarget[0], cycleDisplacement[1] - cycleTarget[1]) / targetLength
    : 0;
  const maxSpeedDeviationMps = track.maxSpeedDeviationMps;
  const closureMps = Math.hypot(
    track.finalVelocity[0] - track.initialVelocity[0],
    track.finalVelocity[1] - track.initialVelocity[1],
  );
  const cycleError = cycleTarget === null
    ? 0
    : Math.hypot(cycleDisplacement[0] - cycleTarget[0], cycleDisplacement[1] - cycleTarget[1]);
  const cycleTolerance = cycleTarget === null ? 0 : Math.max(0.01, targetLength * 0.03);
  const speed = Math.hypot(track.initialVelocity[0], track.initialVelocity[1]);
  const closureTolerance = Math.max(0.02, speed * 0.02);
  let strongest = 0;
  for (const row of rows) strongest = Math.max(strongest, Math.hypot(row.impulse[0], row.impulse[1]));
  const keepsRows = rows.every(
    (row) => Math.hypot(row.impulse[0], row.impulse[1]) >= Math.max(1, strongest * MIN_ROW_SHARE),
  );
  const feasible = cycleError <= cycleTolerance && (!loop || closureMps <= closureTolerance) && keepsRows;
  const jointScore = meanTotal + bodyRelativeError;
  let variance = 0;
  if (contacts.length > 0) {
    const average = contacts.reduce((sum, contact) => sum + contact.meanSlipM, 0) / contacts.length;
    variance = contacts.reduce((sum, contact) => sum + (contact.meanSlipM - average) ** 2, 0) / contacts.length;
  }
  return {
    structures: rows.map((row) => ({ onset: row.onset, shape: copyShape(row.shape) })),
    rows,
    maxSlipM,
    meanSlipM,
    visibleSlipM: visible.max,
    visibleMeanM: visible.mean,
    contacts,
    cycleDisplacement,
    bodyRelativeError,
    closureMps,
    feasible,
    jointScore,
    variance,
    searchScore: jointScore + 2 * Math.max(0, maxSlipM - targetSlipM) +
      speedWeight * maxSpeedDeviationMps,
    maxSpeedDeviationMps,
  };
}

/** Bucket counts the solver tries; the profile allows up to sixteen shape samples. */
const BUCKET_COUNTS: readonly number[] = [4, 6, 8, 12, 16];
/**
 * Smallest suffix impulse of a constrained row, N·s.
 *
 * The constrained candidate keeps every suffix positive, so its shape never rises above its final
 * sample. It is kept beside the negative-tail candidate so the selection can choose either curve.
 */
const BUCKET_SUFFIX_FLOOR_N = 1e-3;
/** Smallest gross impulse a selected row may carry, N·s; a dead limb is not a solution. */
const MIN_ROW_IMPULSE_N = 1;
/** Weight of the per-limb spread in the candidate score, m per m. */
const SPREAD_WEIGHT = 0.25;
/** Weight of the accumulated visible slip in the candidate score, m per m. */
const VISIBLE_WEIGHT = 2;
/**
 * Weight of the body-speed deviation in the candidate score, m per m/s.
 *
 * The flat/slope showcase reads a large per-tick speed swing as stutter even when the slip gates
 * pass. The bucket fit already replays the closed orbit, so the deviation is free to measure; this
 * term lets a smoother row set win when its slip is close. It is a soft trade, not a speed gate.
 */
const SPEED_DEVIATION_WEIGHT = 0.02;

/** Per-bucket impulse response of one candidate onset set. */
interface BucketBasis {
  tickRateHz: number;
  durationS: number;
  sampleCount: number;
  bucketCount: number;
  rowCount: number;
  /** World displacement per unit bucket impulse, packed XY. [row][bucket][sample * 2 + axis]. */
  px: number[][][];
  py: number[][][];
  /** World velocity per unit bucket impulse, packed XY. [row][bucket][sample * 2 + axis]. */
  vx: number[][][];
  vy: number[][][];
}

/** One weighted equation of the bucket solve: `a · x + r0 = 0`. */
interface BucketEquation {
  a: Float64Array;
  r0: number;
  weight: number;
}

/** One equality the bucket solve must satisfy: `a · x = d`. */
interface BucketConstraint {
  a: Float64Array;
  d: number;
}

function wrapTime(time: number, duration: number): number {
  return ((time % duration) + duration) % duration;
}

/** A step-cumulative shape whose only positive increment sits in one bucket. */
function bucketStepShape(bucketCount: number, bucket: number): DeliveryShape {
  return Array.from({ length: bucketCount }, (_, index) => index >= bucket ? 1 : 0);
}

/** Sample one bucket displacement channel at a clip time, linearly between ticks. */
function sampleBucketChannel(
  channel: readonly number[],
  basis: BucketBasis,
  timeS: number,
): number {
  const last = basis.sampleCount - 1;
  const raw = clamp(timeS * basis.tickRateHz, 0, last);
  const before = Math.floor(raw);
  const after = Math.min(last, before + 1);
  const ratio = raw - before;
  const a = channel[before] ?? 0;
  const b = channel[after] ?? a;
  return a + (b - a) * ratio;
}

/**
 * Resolve one onset set to the per-bucket impulse response of every row.
 *
 * Each bucket is a unit impulse delivered over one bucket of the drive window. The response is
 * accumulated in world coordinates, so a row whose yaw changes between plants is still linear.
 */
function buildBucketBasis(
  analysis: AnalysisResult,
  mass: number,
  rows: readonly SlipFitRowInput[],
  onsets: readonly number[],
  loop: boolean,
  tickRateHz: number,
  reference: ReferenceBodyTrack | null,
  bucketCount: number,
): BucketBasis | null {
  const series = analysis.series;
  const durationS = series.times[series.sampleCount - 1] ?? 0;
  if (!(durationS > 0) || !(tickRateHz > 0) || !(bucketCount > 0)) return null;
  const stepS = 1 / tickRateHz;
  const tickCount = Math.max(1, Math.ceil(durationS / stepS - 1e-9));
  const sampleCount = tickCount + 1;
  const contacts: ContactSegment[] = rows.map((row, index) => ({
    id: "bucket-" + index,
    part: row.foot,
    contactIndex: row.contactIndex,
    onset: onsets[index] ?? 0,
    impulse: [1, 0, 0],
    friction: 1,
    shape: [1],
  }));
  const animation: AnimationProfile = {
    id: "bucket",
    animId: analysis.clipName,
    role: "custom",
    contacts,
    binding: EMPTY_BINDING,
    note: "",
  };
  const intervals = buildIntervals(analysis, animation, durationS, loop, reference);
  if (intervals.length === 0) return null;
  const shareX: number[][][] = rows.map(() =>
    Array.from({ length: tickCount }, () => new Array<number>(bucketCount).fill(0)),
  );
  const shareY: number[][][] = rows.map(() =>
    Array.from({ length: tickCount }, () => new Array<number>(bucketCount).fill(0)),
  );
  const stepShapes = Array.from({ length: bucketCount }, (_, bucket) =>
    bucketStepShape(bucketCount, bucket),
  );
  for (const interval of intervals) {
    const rowIndex = rows.findIndex(
      (row) => row.foot === interval.foot && row.contactIndex === interval.contactIndex,
    );
    if (rowIndex < 0) continue;
    const row = rows[rowIndex];
    if (row === undefined) continue;
    const window = intervalTickWindow(interval.startS, interval.endS, tickRateHz);
    const onsetTicks = Math.ceil(Math.max(0, onsets[rowIndex] ?? 0) * tickRateHz - 1e-9);
    const enableTick = window.startTick + onsetTicks;
    const driveWindow = (window.endTick - enableTick) / tickRateHz;
    if (!(driveWindow > MIN_STEP_S)) continue;
    const startShare = clamp01(Math.max(0, -enableTick / tickRateHz) / driveWindow);
    const midpoint = Math.max(0, enableTick) / tickRateHz +
      Math.min(stepS, durationS - Math.max(0, enableTick) / tickRateHz) * 0.5;
    const yawTime = loop ? wrapTime(midpoint, durationS) : clamp(midpoint, 0, durationS);
    const yaw = interpolateScalar(series.rootYaw, series, yawTime);
    const cos = Math.cos(yaw);
    const sin = Math.sin(yaw);
    const worldX = row.axis[0] * cos - row.axis[1] * sin;
    const worldY = row.axis[0] * sin + row.axis[1] * cos;
    let previousU = startShare;
    const endTick = Math.min(tickCount, window.endTick);
    for (let tick = Math.max(0, enableTick); tick < endTick; tick += 1) {
      const timeS = tick / tickRateHz;
      const tickStep = Math.min(stepS, durationS - timeS);
      if (!(tickStep > MIN_STEP_S)) break;
      if (window.endTick / tickRateHz <= timeS + MIN_STEP_S) break;
      const u = clamp01((timeS + tickStep - enableTick / tickRateHz) / driveWindow);
      const u0 = Math.min(previousU, u);
      const u1 = Math.max(previousU, u);
      if (u1 > u0) {
        const targetX = shareX[rowIndex]?.[tick];
        const targetY = shareY[rowIndex]?.[tick];
        if (targetX !== undefined && targetY !== undefined) {
          for (let bucket = 0; bucket < bucketCount; bucket += 1) {
            const shape = stepShapes[bucket];
            if (shape === undefined) continue;
            const contribution = shapeCumulative(shape, u1) - shapeCumulative(shape, u0);
            targetX[bucket] = (targetX[bucket] ?? 0) + contribution * worldX;
            targetY[bucket] = (targetY[bucket] ?? 0) + contribution * worldY;
          }
        }
      }
      previousU = u;
    }
  }
  const px: number[][][] = rows.map(() =>
    Array.from({ length: bucketCount }, () => new Array<number>(sampleCount).fill(0)),
  );
  const py: number[][][] = rows.map(() =>
    Array.from({ length: bucketCount }, () => new Array<number>(sampleCount).fill(0)),
  );
  const vx: number[][][] = rows.map(() =>
    Array.from({ length: bucketCount }, () => new Array<number>(sampleCount).fill(0)),
  );
  const vy: number[][][] = rows.map(() =>
    Array.from({ length: bucketCount }, () => new Array<number>(sampleCount).fill(0)),
  );
  for (let row = 0; row < rows.length; row += 1) {
    for (let bucket = 0; bucket < bucketCount; bucket += 1) {
      const rowVx = vx[row]?.[bucket];
      const rowVy = vy[row]?.[bucket];
      const rowPx = px[row]?.[bucket];
      const rowPy = py[row]?.[bucket];
      if (rowVx === undefined || rowVy === undefined || rowPx === undefined || rowPy === undefined) continue;
      for (let tick = 0; tick < tickCount; tick += 1) {
        const tickStep = Math.min(stepS, durationS - tick / tickRateHz);
        const next = tick + 1;
        rowVx[next] = (rowVx[tick] ?? 0) + (shareX[row]?.[tick]?.[bucket] ?? 0) / mass;
        rowVy[next] = (rowVy[tick] ?? 0) + (shareY[row]?.[tick]?.[bucket] ?? 0) / mass;
        rowPx[next] = (rowPx[tick] ?? 0) +
          ((rowVx[next] ?? 0) + (rowVx[tick] ?? 0)) * 0.5 * tickStep;
        rowPy[next] = (rowPy[tick] ?? 0) +
          ((rowVy[next] ?? 0) + (rowVy[tick] ?? 0)) * 0.5 * tickStep;
      }
    }
  }
  return { tickRateHz, durationS, sampleCount, bucketCount, rowCount: rows.length, px, py, vx, vy };
}

/** Solve one dense equality-constrained least squares over a free variable set. */
function solveBucketFree(
  equations: readonly BucketEquation[],
  constraints: readonly BucketConstraint[],
  free: readonly number[],
): Float64Array | null {
  const usable = constraints.filter((constraint) => {
    for (const variable of free) {
      if (Math.abs(constraint.a[variable] ?? 0) > 1e-12) return true;
    }
    return false;
  });
  const size = free.length + usable.length;
  const matrix = new Float64Array(size * size);
  const rhs = new Float64Array(size);
  for (const equation of equations) {
    const weight = equation.weight * equation.weight;
    for (let i = 0; i < free.length; i += 1) {
      const row = free[i] as number;
      const coefficient = equation.a[row] ?? 0;
      if (coefficient === 0) continue;
      rhs[i] = (rhs[i] ?? 0) - weight * coefficient * equation.r0;
      for (let j = i; j < free.length; j += 1) {
        const column = free[j] as number;
        matrix[i * size + j] = (matrix[i * size + j] ?? 0) +
          weight * coefficient * (equation.a[column] ?? 0);
      }
    }
  }
  for (let i = 0; i < free.length; i += 1) {
    for (let j = 0; j < i; j += 1) matrix[i * size + j] = matrix[j * size + i] ?? 0;
    matrix[i * size + i] = (matrix[i * size + i] ?? 0) + RIDGE;
  }
  usable.forEach((constraint, index) => {
    const multiplier = free.length + index;
    for (let j = 0; j < free.length; j += 1) {
      const coefficient = constraint.a[free[j] as number] ?? 0;
      matrix[j * size + multiplier] = coefficient;
      matrix[multiplier * size + j] = coefficient;
    }
    matrix[multiplier * size + multiplier] = 1e-9;
    rhs[multiplier] = constraint.d;
  });
  const solution = solveDense(matrix, rhs, size);
  if (solution === null) return null;
  return solution.slice(0, free.length);
}

/**
 * Solve every bucket impulse with the loop closure as an exact constraint.
 *
 * With @p lowerBounds omitted the curve is free and may end on a negative tail. With bounds the
 * solve keeps every suffix positive, which is the no-tail candidate.
 */
function solveBucketImpulses(
  equations: readonly BucketEquation[],
  constraints: readonly BucketConstraint[],
  variableCount: number,
  lowerBounds?: ArrayLike<number>,
): Float64Array | null {
  if (lowerBounds === undefined) {
    const free = Array.from({ length: variableCount }, (_, index) => index);
    return solveBucketFree(equations, constraints, free);
  }
  const shift = new Float64Array(variableCount);
  for (let index = 0; index < variableCount; index += 1) {
    shift[index] = Math.max(0, lowerBounds[index] ?? 0);
  }
  const shifted = equations.map((equation) => {
    let r0 = equation.r0;
    for (let index = 0; index < variableCount; index += 1) {
      r0 += (equation.a[index] ?? 0) * (shift[index] ?? 0);
    }
    return { a: equation.a, r0, weight: equation.weight };
  });
  const shiftedConstraints = constraints.map((constraint) => {
    let d = constraint.d;
    for (let index = 0; index < variableCount; index += 1) {
      d -= (constraint.a[index] ?? 0) * (shift[index] ?? 0);
    }
    return { a: constraint.a, d };
  });
  let free: number[] = Array.from({ length: variableCount }, (_, index) => index);
  for (let iteration = 0; iteration < variableCount + 2; iteration += 1) {
    const solution = solveBucketFree(shifted, shiftedConstraints, free);
    if (solution === null) return null;
    let worst = 0;
    let worstIndex = -1;
    for (let index = 0; index < free.length; index += 1) {
      const value = solution[index] ?? 0;
      if (value < worst) {
        worst = value;
        worstIndex = index;
      }
    }
    if (worst >= -1e-9 || worstIndex < 0) {
      const result = new Float64Array(variableCount);
      for (let index = 0; index < free.length; index += 1) {
        result[free[index] as number] = solution[index] ?? 0;
      }
      for (let index = 0; index < variableCount; index += 1) {
        result[index] = (result[index] ?? 0) + (shift[index] ?? 0);
      }
      return result;
    }
    free = free.filter((_, index) => index !== worstIndex);
  }
  return null;
}

/** Build the weighted equations and loop constraints of one bucket candidate. */
function buildBucketSystem(
  basis: BucketBasis,
  rows: readonly SlipFitRowInput[],
  targets: readonly SlipContactTarget[],
  loop: boolean,
  cycleTarget: [number, number] | null,
  initialVelocity: [number, number],
): { equations: BucketEquation[]; constraints: BucketConstraint[] } {
  const bucketCount = basis.bucketCount;
  const rowCount = rows.length;
  const unknownCount = rowCount * bucketCount;
  const equations: BucketEquation[] = [];
  const lastSample = basis.sampleCount - 1;
  const endPx = rows.map((_, rowIndex) =>
    Array.from({ length: bucketCount }, (_, bucket) => basis.px[rowIndex]?.[bucket]?.[lastSample] ?? 0),
  );
  const endPy = rows.map((_, rowIndex) =>
    Array.from({ length: bucketCount }, (_, bucket) => basis.py[rowIndex]?.[bucket]?.[lastSample] ?? 0),
  );
  for (const target of targets) {
    let witnesses = 0;
    for (const keyframe of target.keyframes) witnesses += keyframe.probes.length;
    if (witnesses === 0) continue;
    const weight = 1;
    for (const keyframe of target.keyframes) {
      for (const witness of keyframe.probes) {
        const elapsed = (witness.cycleS + witness.offset * basis.durationS) -
          (witness.pinCycleS + witness.pinOffset * basis.durationS);
        const rowX = new Float64Array(unknownCount);
        const rowY = new Float64Array(unknownCount);
        const span = witness.offset - witness.pinOffset;
        for (let rowIndex = 0; rowIndex < rowCount; rowIndex += 1) {
          const rowPx = basis.px[rowIndex];
          const rowPy = basis.py[rowIndex];
          if (rowPx === undefined || rowPy === undefined) continue;
          for (let bucket = 0; bucket < bucketCount; bucket += 1) {
            const channelX = rowPx[bucket];
            const channelY = rowPy[bucket];
            if (channelX === undefined || channelY === undefined) continue;
            const nowX = sampleBucketChannel(channelX, basis, witness.cycleS);
            const pinX = sampleBucketChannel(channelX, basis, witness.pinCycleS);
            const nowY = sampleBucketChannel(channelY, basis, witness.cycleS);
            const pinY = sampleBucketChannel(channelY, basis, witness.pinCycleS);
            rowX[rowIndex * bucketCount + bucket] =
              nowX - pinX + span * (endPx[rowIndex]?.[bucket] ?? 0);
            rowY[rowIndex * bucketCount + bucket] =
              nowY - pinY + span * (endPy[rowIndex]?.[bucket] ?? 0);
          }
        }
        equations.push({
          a: rowX,
          r0: witness.x - witness.pinX + initialVelocity[0] * elapsed,
          weight,
        });
        equations.push({
          a: rowY,
          r0: witness.y - witness.pinY + initialVelocity[1] * elapsed,
          weight,
        });
      }
    }
  }
  if (cycleTarget !== null) {
    const targetX = new Float64Array(unknownCount);
    const targetY = new Float64Array(unknownCount);
    for (let rowIndex = 0; rowIndex < rowCount; rowIndex += 1) {
      for (let bucket = 0; bucket < bucketCount; bucket += 1) {
        targetX[rowIndex * bucketCount + bucket] = endPx[rowIndex]?.[bucket] ?? 0;
        targetY[rowIndex * bucketCount + bucket] = endPy[rowIndex]?.[bucket] ?? 0;
      }
    }
    equations.push({
      a: targetX,
      r0: -cycleTarget[0] + initialVelocity[0] * basis.durationS,
      weight: 1,
    });
    equations.push({
      a: targetY,
      r0: -cycleTarget[1] + initialVelocity[1] * basis.durationS,
      weight: 1,
    });
  }
  const constraints: BucketConstraint[] = [];
  if (loop) {
    const closureX = new Float64Array(unknownCount);
    const closureY = new Float64Array(unknownCount);
    for (let rowIndex = 0; rowIndex < rowCount; rowIndex += 1) {
      for (let bucket = 0; bucket < bucketCount; bucket += 1) {
        const channelX = basis.vx[rowIndex]?.[bucket];
        const channelY = basis.vy[rowIndex]?.[bucket];
        if (channelX === undefined || channelY === undefined) continue;
        closureX[rowIndex * bucketCount + bucket] = channelX[lastSample] ?? 0;
        closureY[rowIndex * bucketCount + bucket] = channelY[lastSample] ?? 0;
      }
    }
    constraints.push({ a: closureX, d: 0 });
    constraints.push({ a: closureY, d: 0 });
  }
  return { equations, constraints };
}

/** Transform bucket impulses `b_k` to suffix variables `s_k` with `b_k = s_k - s_{k+1}`. */
function transformToSuffix(
  a: Float64Array,
  rowCount: number,
  bucketCount: number,
  variableCount: number,
): Float64Array {
  const result = new Float64Array(variableCount);
  for (let row = 0; row < rowCount; row += 1) {
    for (let bucket = 0; bucket < bucketCount; bucket += 1) {
      const current = a[row * bucketCount + bucket] ?? 0;
      result[row * bucketCount + bucket] = (result[row * bucketCount + bucket] ?? 0) + current;
      if (bucket + 1 < bucketCount) {
        result[row * bucketCount + bucket + 1] =
          (result[row * bucketCount + bucket + 1] ?? 0) - current;
      }
    }
  }
  return result;
}

/** One solved bucket candidate. */
interface BucketCandidate {
  rows: SlipFitRow[];
  initial: [number, number];
  candidate: FitCandidate;
}

/** Fit one bucket count and return the replayed candidate. */
function fitBucketCandidate(
  input: SlipFitInput,
  rows: readonly SlipFitRowInput[],
  targets: readonly SlipContactTarget[],
  reference: ReferenceBodyTrack | null,
  bucketCount: number,
  onsetShare: number,
  allowNegativeTail: boolean,
): BucketCandidate | null {
  const { analysis, mass, loop } = input;
  const tickRateHz = input.tickRateHz ?? SLIP_FIT_TICK_RATE_HZ;
  const onsets = rows.map((row) => {
    const base = clamp(row.onset, 0, row.maxOnset);
    if (!(onsetShare > 0)) return base;
    return clamp(base + Math.max(0, row.maxOnset - base) * onsetShare, 0, row.maxOnset);
  });
  const basis = buildBucketBasis(analysis, mass, rows, onsets, loop, tickRateHz, reference, bucketCount);
  if (basis === null) return null;
  const system = buildBucketSystem(basis, rows, targets, loop, input.cycleTarget, input.initialVelocity);
  const variableCount = rows.length * bucketCount;
  const sEquations: BucketEquation[] = system.equations.map((equation) => ({
    a: transformToSuffix(equation.a, rows.length, bucketCount, variableCount),
    r0: equation.r0,
    weight: equation.weight,
  }));
  const sConstraints: BucketConstraint[] = system.constraints.map((constraint) => ({
    a: transformToSuffix(constraint.a, rows.length, bucketCount, variableCount),
    d: constraint.d,
  }));
  const lowerBounds = allowNegativeTail
    ? undefined
    : new Float64Array(variableCount).fill(BUCKET_SUFFIX_FLOOR_N);
  const solution = solveBucketImpulses(sEquations, sConstraints, variableCount, lowerBounds);
  if (solution === null) return null;
  const fitted: SlipFitRow[] = [];
  for (let rowIndex = 0; rowIndex < rows.length; rowIndex += 1) {
    const row = rows[rowIndex];
    if (row === undefined) continue;
    const buckets = new Array<number>(bucketCount).fill(0);
    for (let bucket = 0; bucket < bucketCount; bucket += 1) {
      const s = solution[rowIndex * bucketCount + bucket] ?? 0;
      const next = bucket + 1 < bucketCount
        ? solution[rowIndex * bucketCount + bucket + 1] ?? 0
        : 0;
      buckets[bucket] = s - next;
    }
    // A negative net means the row's push points against its authored axis; flipping both the
    // axis and the curve keeps the same per-tick world impulse and gives the shape a positive
    // final sample, which the contract requires.
    let axisX = row.axis[0];
    let axisY = row.axis[1];
    const net = buckets.reduce((sum, value) => sum + value, 0);
    if (net < 0) {
      for (let bucket = 0; bucket < bucketCount; bucket += 1) {
        buckets[bucket] = -(buckets[bucket] ?? 0);
      }
      axisX = -axisX;
      axisY = -axisY;
    }
    let gross = 0;
    for (const value of buckets) gross += Math.max(0, value);
    if (!(gross > 1e-6)) continue;
    let cumulative = 0;
    const shape: DeliveryShape = buckets.map((value) => {
      cumulative += value;
      return cumulative / gross;
    });
    if (validateShape(shape) !== null) continue;
    fitted.push({
      foot: row.foot,
      contactIndex: row.contactIndex,
      onset: onsets[rowIndex] ?? 0,
      impulse: [axisX * gross, axisY * gross],
      shape,
    });
  }
  if (fitted.length === 0) return null;
  const initial: [number, number] = input.initialVelocity;
  const speedWeight = input.speedSmooth === true ? SPEED_DEVIATION_WEIGHT : 0;
  const candidate = evaluateRows(
    analysis,
    mass,
    loop,
    tickRateHz,
    fitted,
    targets,
    initial,
    input.cycleTarget,
    input.targetSlipM ?? DEFAULT_TARGET_SLIP_M,
    speedWeight,
  );
  if (candidate === null) return null;
  return { rows: fitted, initial, candidate };
}

/** Standard deviation of the per-limb maximum slip, m. */
function limbSpread(contacts: readonly SlipContactReport[]): number {
  if (contacts.length === 0) return 0;
  const average = contacts.reduce((sum, contact) => sum + contact.maxSlipM, 0) / contacts.length;
  const variance = contacts.reduce((sum, contact) => sum + (contact.maxSlipM - average) ** 2, 0) /
    contacts.length;
  return Math.sqrt(Math.max(0, variance));
}

/** Candidate score: keyframe slip, accumulated sole slip, then the per-limb spread. */
function bucketScore(candidate: FitCandidate, speedWeight: number): number {
  return candidate.maxSlipM +
    VISIBLE_WEIGHT * candidate.visibleSlipM +
    SPREAD_WEIGHT * limbSpread(candidate.contacts) +
    speedWeight * candidate.maxSpeedDeviationMps;
}

/**
 * Fit the drive rows through per-keyframe bucket inversion.
 *
 * Each row is a scalar impulse curve over its drive window. The solve pins every grounded probe
 * at its own touchdown and solves all rows together; the curve may rise and then fall, so a row
 * can brake with a negative tail at the end of its window. The candidate set tries several bucket
 * resolutions and selects the smallest slip, with the per-limb spread as the tie-break.
 */
function fitBucketRows(input: SlipFitInput): SlipFitResult | null {
  if (!(input.mass > 0)) return null;
  const speedWeight = input.speedSmooth === true ? SPEED_DEVIATION_WEIGHT : 0;
  const rows = input.rows.filter((row) => row.target.keyframes.length > 0);
  if (rows.length === 0) return null;
  const targets = rows.map((row) => row.target);
  const reference = buildReferenceBodyTrack(input.analysis, input.direction ?? null);
  const sourceMaxSlipM = reference === null ? 0 : measureSourceProbeSlip(reference, targets);
  const targetSlipM = input.targetSlipM ?? DEFAULT_TARGET_SLIP_M;
  let evaluations = 0;
  let best: BucketCandidate | null = null;
  let pinned: BucketCandidate | null = null;
  const consider = (candidate: BucketCandidate | null): void => {
    if (candidate === null) return;
    evaluations += 1;
    if (candidate.rows.some((row) => Math.hypot(row.impulse[0], row.impulse[1]) < MIN_ROW_IMPULSE_N)) return;
    // Travel is a soft target: a large cycle error would make the following loop start on the
    // wrong foot, while a small error is the price of pinning the probes. A one-shot has no next
    // cycle to absorb it, so its gate is tighter.
    const cycleError = input.cycleTarget === null
      ? 0
      : Math.hypot(
          candidate.candidate.cycleDisplacement[0] - input.cycleTarget[0],
          candidate.candidate.cycleDisplacement[1] - input.cycleTarget[1],
        );
    const targetLength = input.cycleTarget === null
      ? 0
      : Math.hypot(input.cycleTarget[0], input.cycleTarget[1]);
    const cycleLimit = input.loop
      ? Math.max(0.02, targetLength * 0.1)
      : Math.max(0.02, targetLength * 0.03);
    if (cycleError > cycleLimit) return;
      const score = bucketScore(candidate.candidate, speedWeight);
      const bestScore = best === null ? Number.POSITIVE_INFINITY : bucketScore(best.candidate, speedWeight);
    if (score < bestScore) best = candidate;
    if (candidate.candidate.maxSlipM <= targetSlipM) {
      const pinnedScore = pinned === null
        ? Number.POSITIVE_INFINITY
        : bucketScore(pinned.candidate, speedWeight);
      if (score < pinnedScore) pinned = candidate;
    }
  };
  for (const bucketCount of BUCKET_COUNTS) {
    for (const onsetShare of [0, 0.25, 0.5]) {
      for (const allowNegativeTail of [false, true]) {
        const base = fitBucketCandidate(
          input, rows, targets, reference, bucketCount, onsetShare, allowNegativeTail,
        );
        consider(base);
        // A loop can brake on one limb while the other drives. The row axis is a signed cable, so
        // the flip is a second physical candidate, not a numerical trick. Try it only when the
        // upright axis did not already pin, because the flipped solve is otherwise redundant.
        if (rows.length === 2 && (base === null || base.candidate.maxSlipM > targetSlipM)) {
          for (const signs of [[1, -1], [-1, 1], [-1, -1]] as const) {
            const flipped = rows.map((row, index) => {
              const sign = signs[index] ?? 1;
              return sign < 0
                ? { ...row, axis: [-row.axis[0], -row.axis[1]] as [number, number] }
                : row;
            });
            consider(fitBucketCandidate(
              input, flipped, targets, reference, bucketCount, onsetShare, allowNegativeTail,
            ));
          }
        }
      }
    }
  }
  const selected = (pinned ?? best) as BucketCandidate | null;
  if (selected === null) return null;
  const mode: SlipFitMode = selected.candidate.maxSlipM <= targetSlipM ? "pinned" : "variance";
  return {
    rows: selected.rows,
    cycleDisplacement: selected.candidate.cycleDisplacement,
    report: {
      mode,
      targetSlipM,
      maxSlipM: selected.candidate.maxSlipM,
      meanSlipM: selected.candidate.meanSlipM,
      visibleSlipM: selected.candidate.visibleSlipM,
      maxSpeedDeviationMps: selected.candidate.maxSpeedDeviationMps,
      sourceMaxSlipM,
      bodyRelativeError: selected.candidate.bodyRelativeError,
      contacts: selected.candidate.contacts,
      evaluations,
    },
  };
}

/** Per-limb spread of a report, m. */
function reportSpread(report: SlipFitReport): number {
  return limbSpread(report.contacts);
}

/** Candidate score shared by the bucket and legacy solvers. */
function reportScore(report: SlipFitReport, speedWeight: number): number {
  return report.maxSlipM + VISIBLE_WEIGHT * report.visibleSlipM + SPREAD_WEIGHT * reportSpread(report) +
    speedWeight * report.maxSpeedDeviationMps;
}

/**
 * Public entry: solve the rows directly, then compare with the legacy search.
 *
 * The bucket solve is the direct inversion; the legacy search can still win on a clip whose
 * contact pattern the direct buckets cannot represent. The lower score wins, so the selected
 * rows always minimize per-keyframe slip before the per-limb spread.
 */
export function fitSlipRows(input: SlipFitInput): SlipFitResult | null {
  const direct = fitBucketRows(input);
  const legacy = fitSlipRowsLegacy(input);
  if (direct === null) return legacy;
  if (legacy === null) return direct;
  const targetSlipM = input.targetSlipM ?? DEFAULT_TARGET_SLIP_M;
  const directPinned = direct.report.maxSlipM <= targetSlipM;
  const legacyPinned = legacy.report.maxSlipM <= targetSlipM;
  // A row set that meets the per-keyframe target wins over one that does not, even if the latter
  // has a smaller accumulated path; the target is the contract, the visible path is the tie-break.
  if (directPinned !== legacyPinned) return directPinned ? direct : legacy;
  const speedWeight = input.speedSmooth === true ? SPEED_DEVIATION_WEIGHT : 0;
  return reportScore(direct.report, speedWeight) <= reportScore(legacy.report, speedWeight) ? direct : legacy;
}

/** Outcome of one attempted structure set. */
interface Attempt {
  candidate: FitCandidate;
  structures: FitStructure[];
}

/**
 * Legacy shape-search candidate.
 *
 * An outer search moves the onset and the force shape of one row at a time; an inner weighted least
 * squares solves every row vector against the pinned probes of all contacts, the periodic closure of
 * a loop, its measured cycle displacement, and a weak travel-axis prior. The bucket solve cannot
 * represent every contact pattern, so the public entry compares this report with the bucket report
 * by the shared score and keeps the better one. The legacy candidate's own fallback still minimizes
 * the spread of the per-contact mean error.
 */
function fitSlipRowsLegacy(input: SlipFitInput): SlipFitResult | null {
  const { analysis, mass, loop } = input;
  if (!(mass > 0)) return null;
  const rows = input.rows.filter((row) => row.target.keyframes.length > 0);
  if (rows.length === 0) return null;
  const tickRateHz = input.tickRateHz ?? SLIP_FIT_TICK_RATE_HZ;
  const targetSlipM = input.targetSlipM ?? DEFAULT_TARGET_SLIP_M;
  const speedWeight = input.speedSmooth === true ? SPEED_DEVIATION_WEIGHT : 0;
  const maxEvaluations = Math.max(1, input.maxEvaluations ?? MAX_EVALUATIONS);
  const reference = buildReferenceBodyTrack(analysis, input.direction ?? null);
  const targets = rows.map((row) => row.target);
  const sourceMaxSlipM = reference === null ? 0 : measureSourceProbeSlip(reference, targets);
  const initialStructures: FitStructure[] = rows.map((row) => ({
    onset: clamp(row.onset, 0, row.maxOnset),
    shape: copyShape(row.shape),
  }));
  let evaluations = 0;
  const attempt = (structures: readonly FitStructure[]): Attempt | null => {
    if (evaluations >= maxEvaluations) return null;
    evaluations += 1;
    // A shape with a reverse lobe gives impulse back at the start of the drive window. In a loop
    // the stance opens at touchdown, so a positive onset would let the body carry its momentum
    // through the first part of the contact; the kernel has no friction there.
    const normalized = structures.map((structure) => ({
      onset: loop && shapeHasReverseLobe(structure.shape) ? 0 : structure.onset,
      shape: copyShape(structure.shape),
    }));
    const basis = buildBasis(analysis, normalized, rows, loop, tickRateHz, reference);
    if (basis === null) return null;
    const unknownCount = rows.length * 2 + (loop ? 2 : 0);
    const equations = buildEquations(basis, targets, loop, input.cycleTarget, input.initialVelocity, rows.length);
    pushAxisPrior(equations, rows, unknownCount);
    const constraints = buildConstraints(basis, rows.length, loop);
    const solution = solveWithReweighting(equations, constraints, unknownCount);
    if (solution === null) return null;
    const fitted: SlipFitRow[] = rows.map((row, index) => ({
      foot: row.foot,
      contactIndex: row.contactIndex,
      onset: normalized[index]?.onset ?? 0,
      impulse: [
        round2((solution[index * 2] ?? 0) * mass),
        round2((solution[index * 2 + 1] ?? 0) * mass),
      ],
      shape: copyShape(normalized[index]?.shape ?? [1]),
    }));
    // Score from the same measured cycle speed the viewport starts on, not the free start speed
    // the legacy equations solve. A row set that only works from the solved speed is not a cycle.
    const evalInitial: [number, number] = input.initialVelocity;
    const candidate = evaluateRows(
      analysis, mass, loop, tickRateHz, fitted, targets, evalInitial, input.cycleTarget, targetSlipM, speedWeight,
    );
    if (candidate === null) return null;
    const structuresCopy = normalized.map((structure) => ({
      onset: structure.onset,
      shape: copyShape(structure.shape),
    }));
    candidate.structures = structuresCopy;
    return { candidate, structures: structuresCopy };
  };
  const withinTarget = (candidate: FitCandidate): boolean => candidate.maxSlipM <= targetSlipM;
  const initial = attempt(initialStructures);
  if (initial === null) return null;
  let best = initial;
  const validAttempt = (candidate: Attempt): boolean =>
    candidate.candidate.rows.every((row) =>
      validateShape(row.shape) === null &&
      Math.hypot(row.impulse[0], row.impulse[1]) >= MIN_ROW_IMPULSE_N,
    );
  const initialValid = validAttempt(initial);
  let pinnedBest: Attempt | null =
    initialValid && initial.candidate.feasible && withinTarget(initial.candidate) ? initial : null;
  let varianceBest: Attempt | null = initialValid && initial.candidate.feasible ? initial : null;
  const varianceKey = (candidate: FitCandidate): number => candidate.variance + candidate.maxSlipM * 1e-6;
  const consider = (candidate: Attempt): void => {
    if (!validAttempt(candidate)) return;
    if (candidate.candidate.feasible && withinTarget(candidate.candidate)) {
      if (pinnedBest === null || candidate.candidate.jointScore < pinnedBest.candidate.jointScore - 1e-9) {
        pinnedBest = candidate;
      }
    }
    if (!candidate.candidate.feasible) return;
    if (varianceBest === null || varianceKey(candidate.candidate) < varianceKey(varianceBest.candidate)) {
      varianceBest = candidate;
    }
  };
  const onsetShares = [0, 0.1, 0.2, 0.3, 0.4];
  for (let pass = 0; pass < MAX_PASSES; pass += 1) {
    let improved = false;
    for (let rowIndex = 0; rowIndex < rows.length; rowIndex += 1) {
      const row = rows[rowIndex];
      const base = best.structures[rowIndex];
      if (row === undefined || base === undefined) continue;
      const trials: FitStructure[] = [];
      for (const share of onsetShares) {
        trials.push({ onset: clamp(row.maxOnset * (share / 0.4), 0, row.maxOnset), shape: copyShape(base.shape) });
      }
      for (const shape of SHAPE_VARIANTS) trials.push({ onset: base.onset, shape: copyShape(shape) });
      for (const trial of trials) {
        const structures = best.structures.map((structure) => ({
          onset: structure.onset,
          shape: copyShape(structure.shape),
        }));
        structures[rowIndex] = trial;
        const candidate = attempt(structures);
        if (candidate === null) break;
        consider(candidate);
        if (candidate.candidate.searchScore < best.candidate.searchScore - 1e-6) {
          best = candidate;
          improved = true;
        }
      }
      if (evaluations >= maxEvaluations) break;
    }
    if (!improved || evaluations >= maxEvaluations) break;
  }
  // Continuous refinement of the onset, one row at a time.
  for (let pass = 0; pass < 2; pass += 1) {
    let refined = false;
    for (let rowIndex = 0; rowIndex < rows.length; rowIndex += 1) {
      const row = rows[rowIndex];
      const base = best.structures[rowIndex];
      if (row === undefined || base === undefined) continue;
      const trials: FitStructure[] = [];
      const tickS = 1 / tickRateHz;
      for (const delta of [-2, -1, 1, 2]) {
        trials.push({ onset: clamp(base.onset + delta * tickS, 0, row.maxOnset), shape: copyShape(base.shape) });
      }
      for (const trial of trials) {
        const structures = best.structures.map((structure) => ({
          onset: structure.onset,
          shape: copyShape(structure.shape),
        }));
        structures[rowIndex] = trial;
        const candidate = attempt(structures);
        if (candidate === null) break;
        consider(candidate);
        if (candidate.candidate.searchScore < best.candidate.searchScore - 1e-6) {
          best = candidate;
          refined = true;
        }
      }
      if (evaluations >= maxEvaluations) break;
    }
    if (!refined || evaluations >= maxEvaluations) break;
  }
  // Shape refinement: nudge one sample at a time, and let the replay decide. The sampled shape is
  // the authoring unit, so the search moves its samples instead of a named curve parameter.
  for (let pass = 0; pass < 2; pass += 1) {
    let refined = false;
    for (let rowIndex = 0; rowIndex < rows.length; rowIndex += 1) {
      const row = rows[rowIndex];
      const base = best.structures[rowIndex];
      if (row === undefined || base === undefined) continue;
      for (let index = 0; index < base.shape.length; index += 1) {
        for (const delta of [-0.08, -0.03, 0.03, 0.08]) {
          const shape = copyShape(base.shape);
          shape[index] = Math.round(clamp((shape[index] ?? 0) + delta, -1, 1) * 10000) / 10000;
          if (validateShape(shape) !== null) continue;
          const structures = best.structures.map((structure) => ({
            onset: structure.onset,
            shape: copyShape(structure.shape),
          }));
          structures[rowIndex] = { onset: base.onset, shape };
          const candidate = attempt(structures);
          if (candidate === null) break;
          consider(candidate);
          if (candidate.candidate.searchScore < best.candidate.searchScore - 1e-6) {
            best = candidate;
            refined = true;
          }
        }
        if (evaluations >= maxEvaluations) break;
      }
    }
    if (!refined || evaluations >= maxEvaluations) break;
  }
  const selected = pinnedBest ?? varianceBest ?? best;
  if (!validAttempt(selected)) return null;
  const mode: SlipFitMode = pinnedBest !== null ? "pinned" : "variance";
  return {
    rows: selected.candidate.rows,
    cycleDisplacement: selected.candidate.cycleDisplacement,
    report: {
      mode,
      targetSlipM,
      maxSlipM: selected.candidate.maxSlipM,
      meanSlipM: selected.candidate.meanSlipM,
      visibleSlipM: selected.candidate.visibleSlipM,
      maxSpeedDeviationMps: selected.candidate.maxSpeedDeviationMps,
      sourceMaxSlipM,
      bodyRelativeError: selected.candidate.bodyRelativeError,
      contacts: selected.candidate.contacts,
      evaluations,
    },
  };
}
