import type { AnalysisResult } from "../../types/analysis";
import { FEET } from "../../types/common";
import type { Foot, Vec3 } from "../../types/common";

/** One foot's sampled sole path across the clip. */
export interface FootTrajectory {
  foot: Foot;
  points: Vec3[];
}

/** Bone binding point the trajectory reads. */
export type FootTrajectoryAnchor = "toe" | "heel";

/** Maximum points kept per foot; longer clips are decimated evenly. */
export const MAX_TRAJECTORY_POINTS = 320;

/**
 * Sample the world-space path of one calibrated bone point on both feet.
 *
 * The path never switches between heel and toe: the lower of two probes jumps at heel-to-toe
 * roll and leaves a visible kink. Consecutive duplicate points are dropped so a planted foot does
 * not create hundreds of zero-length tube segments. A clip with too little movement returns an
 * empty path, and fixtures without probes fall back to the lower-probe position series.
 */
export function computeFootTrajectories(
  analysis: Pick<AnalysisResult, "series"> | null,
  maxPoints = MAX_TRAJECTORY_POINTS,
  offsetAtTime?: (time: number) => [number, number] | null,
  anchor: FootTrajectoryAnchor = "toe",
): FootTrajectory[] {
  if (analysis === null) return [];
  const { series } = analysis;
  if (series.sampleCount < 2) return [];
  const step = Math.max(1, Math.ceil(series.sampleCount / Math.max(2, maxPoints)));
  const trajectories: FootTrajectory[] = [];
  for (const foot of FEET) {
    const footSeries = series.feet[foot];
    const packed = (anchor === "toe" ? footSeries.toeProbe ?? footSeries.heelProbe : footSeries.heelProbe ?? footSeries.toeProbe) ?? footSeries.position;
    const points: Vec3[] = [];
    let previous: Vec3 | null = null;
    for (let index = 0; index < series.sampleCount; index += step) {
      const offset = offsetAtTime?.(series.times[index] ?? 0) ?? [0, 0];
      const point: Vec3 = [
        (packed[index * 3] ?? 0) + offset[0],
        (packed[index * 3 + 1] ?? 0) + offset[1],
        packed[index * 3 + 2] ?? 0,
      ];
      if (!Number.isFinite(point[0]) || !Number.isFinite(point[1]) || !Number.isFinite(point[2])) continue;
      if (previous !== null) {
        const dx = point[0] - previous[0];
        const dy = point[1] - previous[1];
        const dz = point[2] - previous[2];
        if (Math.hypot(dx, dy, dz) < 1e-4) continue;
      }
      points.push(point);
      previous = point;
    }
    const lastIndex = series.sampleCount - 1;
    const lastOffset = offsetAtTime?.(series.times[lastIndex] ?? 0) ?? [0, 0];
    const last: Vec3 = [
      (packed[lastIndex * 3] ?? 0) + lastOffset[0],
      (packed[lastIndex * 3 + 1] ?? 0) + lastOffset[1],
      packed[lastIndex * 3 + 2] ?? 0,
    ];
    if (previous !== null) {
      const dx = last[0] - previous[0];
      const dy = last[1] - previous[1];
      const dz = last[2] - previous[2];
      if (Math.hypot(dx, dy, dz) > 1e-4) points.push(last);
    }
    if (points.length >= 2) trajectories.push({ foot, points });
  }
  return trajectories;
}
