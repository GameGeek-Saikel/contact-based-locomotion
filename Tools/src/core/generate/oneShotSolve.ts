import type { AnalysisResult } from "../../types/analysis";
import {
  DEFAULT_TARGET_SLIP_M,
  fitSlipRows,
  type SlipFitResult,
  type SlipFitRowInput,
} from "./slipFit";

/** Inputs of the one-shot row set solve. */
export interface OneShotSolveInput {
  analysis: AnalysisResult;
  mass: number;
  /** One row per plant, in playback order, with each plant its own direction. */
  rows: SlipFitRowInput[];
  /** Measured body displacement over the whole clip, world XY, m. */
  cycleTarget: [number, number] | null;
  /** Measured body velocity at the clip start, world XY, m/s. */
  initialVelocity: [number, number];
  /** Travel axis the body reference follows, world XY. */
  direction: [number, number] | null;
}

/**
 * Solve every one-shot contact row together against the measured body motion.
 *
 * A one-shot is a sequence of plants, not one treadmill: its entry support, its push, and the
 * flight between them carry different body speeds, and during double support two rows share the
 * same acceleration. The rows are therefore solved as one set, so a row cannot pin its own probe
 * while the other foot slides. The engine is the same slip fit a loop uses; the difference is that
 * the entry velocity and the total travel are measured values, not a periodic fixed point.
 */
export function solveOneShotContacts(input: OneShotSolveInput): SlipFitResult | null {
  return fitSlipRows({
    analysis: input.analysis,
    mass: input.mass,
    loop: false,
    rows: input.rows,
    cycleTarget: input.cycleTarget,
    initialVelocity: input.initialVelocity,
    direction: input.direction,
    targetSlipM: DEFAULT_TARGET_SLIP_M,
  });
}
